#include "audio.h"
#include <string.h>
#include "codec.h"
#include "emmc.h"
#include "disk.h"
#include "leds.h"
#include "pwm.h"
#include "util.h"

#include <zephyr/device.h>
#include <zephyr/drivers/i2s.h>

/* 24-bit SWIDTH, stereo, 48 kHz. Per the nRF52840 PS (I2S → EasyDMA), a memory
 * word at SWIDTH=24Bit holds "one right-aligned 24-bit sample sign extended to
 * 32 bit" — i.e. sample in bits[23:0], NOT bits[31:8]. CONFIG.ALIGN (which
 * Zephyr sets to Left for I2S format) only affects framing on the wire, not the
 * RAM layout. So a 16-bit sample is scaled to full 24-bit scale with << 8.
 * Do not "fix" that shift to << 16 — it would clip everything by 8 bits. */
#define FRAMES_PER_BLOCK 128u
#define CHANNELS         2u
#define BYTES_PER_WORD   4u
#define BLOCK_BYTES      (FRAMES_PER_BLOCK * CHANNELS * BYTES_PER_WORD)
#define NUM_BLOCKS       48u   /* ~128 ms TX runway: absorbs a 23 ms read burst + heavy
                              * main-thread preemption without underrunning the I2S DMA */
#define I2S_TIMEOUT_MS   200u

K_MEM_SLAB_DEFINE_STATIC(s_tx_slab, BLOCK_BYTES, NUM_BLOCKS, 4);

#define FEED_STACK 2048
K_THREAD_STACK_DEFINE(s_feed_stack, FEED_STACK);
static struct k_thread s_feed_thread;

static const struct device *s_i2s;
static volatile audio_source_t s_source = AUDIO_SRC_SILENCE;
static volatile bool s_running;

/* ── 440 Hz sine via a 2nd-order resonator (no libm) ─────────────────────── */
/* y[n] = K·y[n-1] − y[n-2] with y[-1]=0, y[0]=A·sin(w) gives y[n] = A·sin(w(n+1)),
 * so TONE_A is the PEAK, not the seed. The old 4.0e7 was 4.8× past 24-bit full
 * scale (±8388607) and wrapped into a buzz — the "y1_init ≈ 2.3e6 fits" note
 * only checked the first sample. 2.0e6 ≈ −12 dBFS: clearly audible as a fault
 * indicator without being painful. */
#define TONE_A   2.0e6f
#define TONE_K   1.9966822f   /* 2·cos(2π·440/48000) */
#define TONE_SW  0.0575539f   /*   sin(2π·440/48000) */
static float s_y1, s_y2;

static void tone_reset(void)
{
	s_y2 = 0.0f;
	s_y1 = TONE_A * TONE_SW;
}

/* ── IMA-ADPCM decoder ─────────────────────────────────────────────────────
 * Channels 0 (L) and 1 (R) of stem 0. State carries across blocks.
 * Disk layout: ch0 = bytes [0..63], ch1 = bytes [64..127], low nibble first.
 */
/* Each flash entry packs a signed delta above the next step index.
 * Keep IMA's separate truncations, including for negative nibbles. */
#define DELTA(d,n) (((d)>>3) + ((n)&1 ? (d)>>2 : 0) + ((n)&2 ? (d)>>1 : 0) + ((n)&4 ? (d) : 0))
#define ENTRY(i,d,n,j) (DELTA(d,n) * ((n)&8 ? -256 : 256) + CLAMP((i)+(j),0,88))
#define HALF(i,d,n) ENTRY(i,d,n,-1), ENTRY(i,d,n+1,-1), ENTRY(i,d,n+2,-1), ENTRY(i,d,n+3,-1), \
                    ENTRY(i,d,n+4,2), ENTRY(i,d,n+5,4), ENTRY(i,d,n+6,6), ENTRY(i,d,n+7,8)
#define ROW(i,d) { HALF(i,d,0), HALF(i,d,8) }
static const int32_t s_ima[89][16] = {
	ROW(0,7), ROW(1,8), ROW(2,9), ROW(3,10), ROW(4,11),
	ROW(5,12), ROW(6,13), ROW(7,14), ROW(8,16), ROW(9,17),
	ROW(10,19), ROW(11,21), ROW(12,23), ROW(13,25), ROW(14,28),
	ROW(15,31), ROW(16,34), ROW(17,37), ROW(18,41), ROW(19,45),
	ROW(20,50), ROW(21,55), ROW(22,60), ROW(23,66), ROW(24,73),
	ROW(25,80), ROW(26,88), ROW(27,97), ROW(28,107), ROW(29,118),
	ROW(30,130), ROW(31,143), ROW(32,157), ROW(33,173), ROW(34,190),
	ROW(35,209), ROW(36,230), ROW(37,253), ROW(38,279), ROW(39,307),
	ROW(40,337), ROW(41,371), ROW(42,408), ROW(43,449), ROW(44,494),
	ROW(45,544), ROW(46,598), ROW(47,658), ROW(48,724), ROW(49,796),
	ROW(50,876), ROW(51,963), ROW(52,1060), ROW(53,1166), ROW(54,1282),
	ROW(55,1411), ROW(56,1552), ROW(57,1707), ROW(58,1878), ROW(59,2066),
	ROW(60,2272), ROW(61,2499), ROW(62,2749), ROW(63,3024), ROW(64,3327),
	ROW(65,3660), ROW(66,4026), ROW(67,4428), ROW(68,4871), ROW(69,5358),
	ROW(70,5894), ROW(71,6484), ROW(72,7132), ROW(73,7845), ROW(74,8630),
	ROW(75,9493), ROW(76,10442), ROW(77,11487), ROW(78,12635), ROW(79,13899),
	ROW(80,15289), ROW(81,16818), ROW(82,18500), ROW(83,20350), ROW(84,22385),
	ROW(85,24623), ROW(86,27086), ROW(87,29794), ROW(88,32767),
};
#undef ROW
#undef HALF
#undef ENTRY
#undef DELTA

struct decoder {
	int16_t pred[8];
	uint8_t idx[8];
};
static struct decoder s_dec;
static uint32_t s_song_block_start;
static uint32_t s_song_block_count;
static uint32_t s_cur_block;
static volatile bool s_playing;

/* Basic-mode loop state.  Looping is momentary: the UI owns the hold gesture
 * and clears this flag when Play is released. */
#define LOOP_DIV_COUNT 5u
static const uint8_t s_loop_divisors[LOOP_DIV_COUNT] = { 1u, 2u, 4u, 8u, 16u };
/* 128 frames/block at 48 kHz = 375 blocks/second.  A loop must be short
 * enough to repeat while Play is being held; deriving its length from the
 * entire song made a 1/4 setting take tens of seconds on a long stem. */
#define LOOP_BASE_BLOCKS 375u
static volatile bool s_loop_active;
static volatile bool s_loop_start_req;
static volatile uint8_t s_loop_div_idx = 2u;
static uint32_t s_loop_start, s_loop_end;
static struct decoder s_loop_dec;

/* The prefetch and levels share a 48 KiB pool with the loop and
 * reverse caches. Shorter reads leave 8 KiB of the original 56 KiB
 * for a stereo PCM ring that stays valid across all playback modes. */
#define PREFETCH_BLOCKS 48u
#define LOOP_CAP_BLOCKS 96u
#define LVL_MAX_BYTES   24576u
#define WINDOW 48u
#define PCM_FRAMES 2048u
static int16_t s_ring[PCM_FRAMES * CHANNELS] __aligned(4);
union audio_buf {
	struct {
		uint8_t pf[PREFETCH_BLOCKS * 512u];
		uint8_t lvl[LVL_MAX_BYTES];
	} normal;
	struct {
		uint8_t encoded[WINDOW][512];
		int16_t pcm[WINDOW][256];
	} reverse;
	uint8_t loop[LOOP_CAP_BLOCKS * 512u];
};
static union audio_buf s_audio_buf __aligned(4);
#define s_pf_buf  s_audio_buf.normal.pf
#define s_lvl_ram s_audio_buf.normal.lvl
/* Loop cache view is s_audio_buf.loop (loop_preload / fill_block). */

static bool     s_loop_cache_ok;  /* loop_len fits in cache and it is loaded */
static uint32_t s_loop_len;       /* blocks in the loop */
static uint32_t s_loop_pos;       /* next cache index to serve (0..loop_len-1) */
static volatile bool s_loop_pf_dirty;  /* loop stopped: reset prefetch on feed */
static volatile bool s_lvl_loaded;     /* level array read into RAM for this song */

static void loop_set_end(void)
{
	uint32_t len = LOOP_BASE_BLOCKS / s_loop_divisors[s_loop_div_idx];
	if (len == 0) len = 1;
	if (len > s_song_block_count) len = s_song_block_count;
	s_loop_end = s_loop_start + len;
	if (s_loop_end > s_song_block_count) s_loop_end = s_song_block_count;
}

/* Load the whole loop region into s_audio_buf.loop so every wrap can be served
 * from RAM with no eMMC access.  Runs on the feed thread once, at loop start. */
static void loop_preload(void)
{
	s_loop_len = s_loop_end - s_loop_start;
	s_loop_cache_ok = false;
	if (s_loop_len == 0 || s_loop_len > LOOP_CAP_BLOCKS) return;
	/* s_audio_buf.loop aliases s_lvl_ram. Invalidate baked levels before the
	 * read so a failed/partial load cannot be treated as VU data, and so a
	 * successful load is re-fetched after the loop ends. */
	s_lvl_loaded = false;
	if (emmc_read_audio(s_song_block_start + s_loop_start, s_audio_buf.loop, s_loop_len)) {
		s_loop_cache_ok = true;
		s_loop_pos = 0;
	}
}

/* Playlist: feed thread advances to the next catalog song at end-of-song,
 * wrapping after the last. disk_read_song runs in the feed thread (same thread
 * that owns the eMMC during playback) — no cross-thread bus race. */
static uint16_t s_song_count;     /* total catalog entries */
static uint16_t s_cur_song;       /* current catalog index */
static volatile int s_skip_req;   /* +1 = next, -1 = prev (rocker); 0 = none */

static void lvl_setup(uint32_t block_start, uint32_t block_count);

/* Move to the next valid catalog song in direction dir (+1 next, -1 prev),
 * wrapping. Runs in the feed thread (disk_read_song = eMMC). */
static void change_song(int dir)
{
	if (s_song_count == 0) return;
	disk_song_entry_t e;
	int n = (int)s_song_count;
	for (int step = 1; step <= n; step++) {
		int idx = ((int)s_cur_song + dir * step) % n;
		if (idx < 0) idx += n;
		/* block_count == 0 must be skipped like a free slot: adopting it makes
		 * the refill below ask for 0 blocks, emmc_read_blocks fails, and the
		 * feed falls through to the 440 Hz error tone — forever, since the
		 * position never advances past the end. */
		if (disk_read_song((uint16_t)idx, &e) && e.name[0] != '\0' && e.block_count > 0) {
			s_cur_song          = (uint16_t)idx;
			s_song_block_start  = e.block_start;
			s_song_block_count  = e.block_count;
			lvl_setup(e.block_start, e.block_count);
			return;
		}
	}
	/* No other valid song — current one just loops (start/count unchanged). */
}

/* Prefetch: one slow bit-bang CMD17 per 128-frame buffer (~2-3 ms) can't keep
 * up with the 2.67 ms playback budget → underrun buzz. Read PREFETCH_BLOCKS at
 * once via CMD18 streaming (amortizes command overhead) and decode from RAM. */
/* (PREFETCH_BLOCKS is defined above with the loop cache; it shares s_pf_buf.) */
static uint32_t s_pf_pos;    /* next block index within s_pf_buf to decode */
static uint32_t s_pf_count;  /* valid blocks currently in s_pf_buf */
static volatile uint32_t s_last_read_us;  /* diag: µs per block of last refill */
static volatile int32_t  s_peak;          /* peak-hold since last read (v1 LED VU fallback) */

/* ── Feed-thread health counters (read via USB AUDIO_DIAG) ─────────────────── */
static volatile uint32_t s_recoveries;    /* TX underrun recoveries (alloc timeout → DROP/START) */
static volatile uint32_t s_write_fails;   /* i2s_write() failures */
static volatile uint32_t s_max_read_us;   /* worst per-block eMMC read time seen (budget 2670) */
static volatile uint32_t s_blocks_fed;    /* total blocks handed to i2s_write */

/* Per-stem mix gain (0..256, 256 = unity), driven live by the 4 faders from the
 * main thread. Default unity so playback is full until faders are read. */
static volatile uint16_t s_stem_gain[4] = {256u, 256u, 256u, 256u};
void audio_set_stem_gains(const uint16_t g[4])
{
	for (int i = 0; i < 4; i++) s_stem_gain[i] = g[i] > 256u ? 256u : g[i];
}

/* ── Baked per-stem VU levels (disk v3) ─────────────────────────────────────
 * rome bakes 4 level bytes per LVL_DECIM audio blocks — one peak per stem
 * (each >> 7, 0..255) — stored interleaved [s0,s1,s2,s3, …]. The whole array is
 * loaded into RAM once at song start (no recurring eMMC during playback). The
 * track LEDs dim to each stem's level; the overall pb-LED meter sums the four
 * scaled by the live fader gains. Index = (cur_block / LVL_DECIM) * 4 + stem;
 * on a feed stall cur_block freezes so the meter holds rather than dropping. */
#define LVL_DECIM     16u       /* audio blocks per baked level sample — must match rome */
#define LVL_STEMS     4u        /* bytes per sample (one peak per stem) */
/* (LVL_MAX_BYTES is defined above with the loop cache; s_lvl_ram shares it.) */

static bool              s_lvl_enabled;   /* disk reports v2 → levels present */
static bool              s_lvl_present;   /* current song has a level region */
static uint32_t          s_lvl_start;     /* first level block of current song */
static uint32_t          s_lvl_blocks;    /* level blocks to read (capped) */
static uint32_t          s_lvl_count;     /* valid level bytes in s_lvl_ram */

/* Recompute the level region for a song from its (audio) block_start/count. */
static void lvl_setup(uint32_t block_start, uint32_t block_count)
{
	s_lvl_present = s_lvl_enabled && block_count > 0;
	s_lvl_start   = block_start + block_count;
	uint32_t bytes = ((block_count + LVL_DECIM - 1u) / LVL_DECIM) * LVL_STEMS;
	if (bytes > LVL_MAX_BYTES) bytes = LVL_MAX_BYTES;
	s_lvl_count   = bytes;
	s_lvl_blocks  = (bytes + 511u) / 512u;
	s_lvl_loaded  = false;
}

/* Basic mode's only effect: gate one or more stems while their track
 * buttons are held with function down (see audio.h). Bit s = stem s gated;
 * 0 = none. Fixed-rate chop (no tempo sync available -- same constraint as
 * looping) rather than a musical subdivision: half the cycle on, half off,
 * shared across every gated stem so they chop in sync with each other. */
static volatile uint8_t s_gate_mask;
#define GATE_CYCLE_BLOCKS 47u   /* ~125 ms full cycle -- a typical gate/stutter rate */
void audio_set_gate_mask(uint8_t mask) { s_gate_mask = mask & 0x0Fu; }

/* ── Buffer fill ────────────────────────────────────────────────────────────── */

/* Mix one 512-byte ADPCM block into 128 stereo frames in the ring or
 * reverse cache. Keep full precision until all four stems are summed. */
static int32_t s_pcm[FRAMES_PER_BLOCK * CHANNELS];

static inline int unpack(int pred, int entry)
{
	return __SSAT(pred + (entry >> 8), 16);
}

static __attribute__((optimize("O3"))) void decode_block(const uint8_t *blk, int16_t *dest, uint32_t block)
{
	int32_t *buf = s_pcm;
	uint8_t gate = block % GATE_CYCLE_BLOCKS < GATE_CYCLE_BLOCKS / 2 ? 0 : s_gate_mask;
	/* Keep the predictor in a register for a whole channel. Muted stems
	 * still advance so that restoring the gain is sample synchronous. */
	for (int ch = 0; ch < 8; ch++) {
		int gain = gate & (1u << (ch / 2)) ? 0 : s_stem_gain[ch / 2];
		int pred = s_dec.pred[ch];
		unsigned idx = s_dec.idx[ch];
		int32_t *out = buf + (ch & 1);
#pragma GCC unroll 4
		for (int i = 0; i < 64; i++) {
			unsigned byte = *blk++;
			int entry = s_ima[idx][byte & 15];
			pred = unpack(pred, entry);
			out[4 * i] = (ch < 2 ? 0 : out[4 * i]) + pred * gain;
			entry = s_ima[(uint8_t)entry][byte >> 4];
			pred = unpack(pred, entry);
			out[4 * i + 2] = (ch < 2 ? 0 : out[4 * i + 2]) + pred * gain;
			idx = (uint8_t)entry;
		}
		s_dec.pred[ch] = pred;
		s_dec.idx[ch] = idx;
	}
	/* Four full-scale Q8 products fit in 26 signed bits. */
#pragma GCC unroll 8
	for (int i = 0; i < 256; i++) dest[i] = buf[i] >> 10;
}

/* Continuous ADPCM has no seek headers. Save state every 48 blocks,
 * then decode a small window forward and emit stereo pairs backwards.
 * The prefetch and level storage holds both encoded and decoded halves. */
#define HISTORY 640u
static struct decoder s_history[HISTORY], s_before[WINDOW];
static uint32_t s_oldest, s_reverse_left;

static void checkpoint(void)
{
	if (s_cur_block % WINDOW) return;
	uint32_t index = s_cur_block / WINDOW;
	s_history[index % HISTORY] = s_dec;
	if (index >= HISTORY && index - HISTORY + 1 > s_oldest)
		s_oldest = index - HISTORY + 1;
}

static bool reverse_block(int16_t *buf)
{
	if (s_cur_block <= s_oldest * WINDOW) return false;
	if (!s_reverse_left) {
		s_lvl_loaded = false;
		uint32_t index = (s_cur_block - 1) / WINDOW;
		uint32_t start = index * WINDOW;
		uint32_t count = s_cur_block - start;
		if (!emmc_read_audio(s_song_block_start + start,
				     s_audio_buf.reverse.encoded[0], count)) return false;
		s_dec = s_history[index % HISTORY];
		for (uint32_t i = 0; i < count; i++) {
			s_before[i] = s_dec;
			decode_block(s_audio_buf.reverse.encoded[i],
				     s_audio_buf.reverse.pcm[i], start + i);
		}
		s_reverse_left = count;
	}
	uint32_t pos = --s_reverse_left;
	const int16_t *pcm = s_audio_buf.reverse.pcm[pos];
	for (int i = 0; i < 256; i += 2) {
		buf[i] = pcm[254 - i];
		buf[i+1] = pcm[255 - i];
	}
	s_dec = s_before[pos];
	s_cur_block--;
	return true;
}

static bool forward_block(int16_t *buf)
{
	/* Consume loop start on the feed thread so the saved ADPCM state and
	 * block position are an atomic, decoder-owned boundary. */
	if (s_loop_start_req && s_cur_block < s_song_block_count) {
		s_loop_start_req = false;
		s_loop_start = s_cur_block;
		s_loop_dec = s_dec;
		loop_set_end();
		s_loop_active = s_loop_end > s_loop_start;
		loop_preload();
		s_loop_pf_dirty = false;
	}

	/* Loop stopped (Play released / song changed): drop any stale prefetch
	 * so the normal path re-reads from the current position, and drop the
	 * cache we no longer need. */
	if (s_loop_pf_dirty) {
		s_loop_pf_dirty = false;
		s_loop_cache_ok = false;
		s_lvl_loaded = false;  /* loop cache reused the level RAM */
		s_pf_pos = s_pf_count = 0;
	}

	/* Seamless in-RAM loop: every pass is served from s_loop_buf, never
	 * touching eMMC, so the wrap is an instant pointer reset (no stall). */
	if (s_loop_active && s_loop_cache_ok) {
		checkpoint();
		decode_block(s_audio_buf.loop + s_loop_pos * 512u, buf, s_cur_block);
		if (++s_loop_pos >= s_loop_len) {
			s_loop_pos = 0;
			s_cur_block = s_loop_start;
			s_dec = s_loop_dec;
		} else {
			s_cur_block++;
		}
		return true;
	}

	if (s_loop_active && s_cur_block >= s_loop_end) {
		s_cur_block = s_loop_start;
		s_pf_pos = s_pf_count = 0;
		s_dec = s_loop_dec;
	} else if (s_cur_block >= s_song_block_count) {
		change_song(1);
		s_cur_block = 0;
		s_pf_pos = s_pf_count = 0;   /* force refill from block 0 */
		s_dec = (struct decoder){0};
		s_oldest = 0;
		s_loop_active = false;
		s_loop_cache_ok = false;
	}

	/* Refill prefetch buffer when exhausted (batched CMD18 streaming read). */
	if (s_pf_pos >= s_pf_count) {
		uint32_t remaining = (s_cur_block < s_song_block_count)
			? s_song_block_count - s_cur_block : 0;
		uint32_t n = remaining < PREFETCH_BLOCKS ? remaining : PREFETCH_BLOCKS;
		if (n == 0)
			return false;
		uint32_t t0 = k_cycle_get_32();
		bool ok = emmc_read_audio(s_song_block_start + s_cur_block, s_pf_buf, n);
		uint32_t dt = k_cycle_get_32() - t0;
		/* µs per block = cycles / (cyc_per_us) / n */
		s_last_read_us = k_cyc_to_us_floor32(dt) / (n ? n : 1u);
		if (s_last_read_us > s_max_read_us) s_max_read_us = s_last_read_us;
		if (ok) {
			s_pf_count = n;
			s_pf_pos   = 0;
		} else {
			s_pf_count = s_pf_pos = 0;
			return false;
		}

		/* Load the whole (decimated) level array into RAM once, at the
		 * first refill of the song, while we own the bus. One-time only. */
		if (s_lvl_present && !s_lvl_loaded && s_last_read_us <= 700) {
			if (emmc_read_audio(s_lvl_start, s_lvl_ram, s_lvl_blocks))
				s_lvl_loaded = true;
		}
	}

	{
		const uint8_t *blk = s_pf_buf + s_pf_pos * 512u;
		s_pf_pos++;
		checkpoint();
		decode_block(blk, buf, s_cur_block++);
		return true;
	}
}

#include "transport.h"

static struct transport s_transport;
static volatile int s_shuttle;
static volatile bool s_hard_stop, s_coasting;

/* The factory transmitter taps I2S before the two analog volume controls.
 * Scale the final, already mixed 24-bit stereo signal. Unity on local routes
 * is bit exact. A linked ramp avoids steps on a route or volume change. */
static volatile unsigned s_output_target = 256;
static unsigned s_output_gain = 256;

uint32_t audio_queue_barrier(void)
{
	/* Up to 48 buffers in flight plus two 128-frame blocks for a
	 * full-range gain change and one block that may already be filling. */
	return s_blocks_fed + NUM_BLOCKS + 3;
}

bool audio_queue_passed(uint32_t barrier)
{
	return (int32_t)(s_blocks_fed - barrier) >= 0;
}

void audio_output_level(bool wireless, unsigned level)
{
	static const uint8_t gain[] = {0, 8, 15, 24, 38, 60, 96, 152};
	s_output_target = wireless ? gain[level & 7u] : 256;
}

static __attribute__((optimize("O3"))) void output_gain(int32_t *buf)
{
	int target = s_output_target, gain = s_output_gain;
	if (gain == target) {
		if (gain == 256) return;
		/* Keep level zero on the same word-wide path. The size-optimized
		 * C library clears byte by byte, which costs more than scaling. */
#pragma GCC unroll 4
		for (int i = 0; i < FRAMES_PER_BLOCK * 2; i++)
			buf[i] = buf[i] * gain >> 8;
		return;
	}
	for (int i = 0; i < FRAMES_PER_BLOCK * 2; i += 2) {
		gain += (target > gain) - (target < gain);
		buf[i] = buf[i] * gain >> 8;
		buf[i + 1] = buf[i + 1] * gain >> 8;
	}
	s_output_gain = gain;
}

static void fill_block(int32_t *buf)
{
	if (s_source == AUDIO_SRC_TONE) {
		for (int i = 0; i < 256; i += 2) {
			float y = TONE_K * s_y1 - s_y2;
			s_y2 = s_y1;
			s_y1 = y;
			buf[i] = buf[i+1] = (int32_t)y;
		}
		output_gain(buf);
		return;
	}
	if (s_hard_stop) {
		s_hard_stop = false;
		s_transport = (struct transport){0};
		s_coasting = false;
	}
	if (s_source != AUDIO_SRC_ADPCM || !s_song_block_count || emmc_write_multi_active()) {
		memset(buf, 0, BLOCK_BYTES);
		s_output_gain = s_output_target;
		return;
	}
	int skip = s_skip_req;
	if (skip && !s_transport.speed) {
		s_skip_req = 0;
		change_song(skip);
		skip = 0;
		s_dec = (struct decoder){0};
		s_cur_block = s_oldest = s_pf_pos = s_pf_count = s_reverse_left = 0;
		s_loop_active = s_loop_cache_ok = s_loop_start_req = false;
		s_transport = (struct transport){0};
	}
	int dir = s_shuttle;
	int target = !s_playing || skip ? 0 : dir < 0 ? -UNITY : dir > 0 ? FAST : UNITY;
	s_coasting = transport_render(&s_transport, buf, target);
	if (s_coasting && !s_lvl_loaded) {
		int peak = 0;
		for (int i = 0; i < 256; i += 4) {
			int v = buf[i] >> 8;
			if (v < 0) v = -v;
			if (v > peak) peak = v;
		}
		if (peak > s_peak) s_peak = peak;
	}
	output_gain(buf);
}

static void feed_main(void *a, void *b, void *c)
{
	(void)a; (void)b; (void)c;

	/* Prime a deep queue before START so the first (bursty) eMMC refill has
	 * full TX runway. TX queue holds NUM_BLOCKS; fill all but one. Stop early
	 * and graceful if a write can't be queued. */
	int primed = 0;
	for (int i = 0; i < (int)NUM_BLOCKS - 1; i++) {
		void *blk;
		if (k_mem_slab_alloc(&s_tx_slab, &blk, K_FOREVER) != 0) break;
		fill_block((int32_t *)blk);
		if (i2s_write(s_i2s, blk, BLOCK_BYTES) != 0) {
			k_mem_slab_free(&s_tx_slab, blk);
			break;
		}
		primed++;
	}
	if (primed == 0) return;

	if (i2s_trigger(s_i2s, I2S_DIR_TX, I2S_TRIGGER_START) != 0) return;
	s_running = true;

	while (1) {
		void *blk;

		/* Alloc-timeout = TX underrun (eMMC stall drained the queue) or i2s
		 * error state. Recover and keep going — NEVER exit the thread, or audio
		 * dies for good and play can't restart it. */
		if (k_mem_slab_alloc(&s_tx_slab, &blk, K_MSEC(I2S_TIMEOUT_MS)) != 0) {
			s_recoveries++;
			i2s_trigger(s_i2s, I2S_DIR_TX, I2S_TRIGGER_DROP);
			/* DROP returns all queued buffers to the slab. Re-prime the FULL
			 * queue (not just 2) before restarting — a shallow re-prime drains
			 * before the next ~20 ms eMMC prefetch read completes and underruns
			 * again, cascading. Full runway lets a transient underrun self-heal. */
			for (int i = 0; i < (int)NUM_BLOCKS - 1; i++) {
				/* Bounded, NOT K_FOREVER: this assumed DROP always returns every
				 * queued buffer to the slab. If DROP fails (i2s in an error
				 * state) nothing is freed, and a K_FOREVER alloc parks the feed
				 * thread for good — audio dies permanently with no way back,
				 * since only this thread can restart the stream. */
				if (k_mem_slab_alloc(&s_tx_slab, &blk, K_MSEC(I2S_TIMEOUT_MS)) != 0) break;
				fill_block((int32_t *)blk);
				if (i2s_write(s_i2s, blk, BLOCK_BYTES) != 0) {
					k_mem_slab_free(&s_tx_slab, blk);
					break;
				}
			}
			i2s_trigger(s_i2s, I2S_DIR_TX, I2S_TRIGGER_START);
			continue;
		}

		fill_block((int32_t *)blk);
		if (i2s_write(s_i2s, blk, BLOCK_BYTES) != 0) {
			s_write_fails++;
			k_mem_slab_free(&s_tx_slab, blk);
			/* DMA not running (no BCLK yet or error). Drop into the recovery
			 * path on the next iteration via a short yield. */
			i2s_trigger(s_i2s, I2S_DIR_TX, I2S_TRIGGER_DROP);
			k_sleep(K_MSEC(2));
		} else {
			s_blocks_fed++;
		}
	}
}

/* ── Public API ─────────────────────────────────────────────────────────────── */

bool audio_init(void)
{
	codec_note_audio(0, 1);
	s_i2s = DEVICE_DT_GET(DT_NODELABEL(i2s0));
	if (!device_is_ready(s_i2s)) { codec_note_audio(0, 2); return false; }

	struct i2s_config cfg = {0};
	/* SWIDTH=24 (nRF I2S max; 32 is rejected as EINVAL). Samples are
	 * right-aligned in bits[23:0] of each 32-bit word, MSB(bit23) sent first. */
	cfg.word_size      = 24u;
	cfg.channels       = CHANNELS;
	cfg.format         = I2S_FMT_DATA_FORMAT_I2S;
	cfg.options        = I2S_OPT_BIT_CLK_SLAVE | I2S_OPT_FRAME_CLK_SLAVE;
	cfg.frame_clk_freq = 48000u;
	cfg.mem_slab       = &s_tx_slab;
	cfg.block_size     = BLOCK_BYTES;
	cfg.timeout        = I2S_TIMEOUT_MS;

	int cfg_ret = i2s_configure(s_i2s, I2S_DIR_TX, &cfg);
	codec_note_audio(cfg_ret, 3);
	if (cfg_ret != 0) return false;

	/* Preemptible priority 5 — ABOVE the main thread (lowered to 10) so main's
	 * button/USB/LED work can never starve the feed (that starvation was the old
	 * underrun cause), but BELOW the UI thread (priority 1) so the faders + LED
	 * meters can preempt the feed's long bit-bang eMMC reads and stay real-time.
	 * A cooperative feed could not be preempted at all, which froze the UI for
	 * ~68 ms per read. The feed yields to main whenever its alloc/i2s_write
	 * blocks (TX queue full), which is often, so main still gets WDT/buttons. */
	k_thread_create(&s_feed_thread, s_feed_stack, FEED_STACK,
			feed_main, NULL, NULL, NULL,
			K_PRIO_PREEMPT(5), K_FP_REGS, K_NO_WAIT);
	k_thread_name_set(&s_feed_thread, "i2s_feed");

	k_sleep(K_MSEC(20));
	/* Leave both outputs muted. main() applies the saved volume and jack
	 * routing; unmuting the speaker here caused a boot pop (wrong level, and
	 * the speaker path live even with headphones already plugged in). */

	codec_note_audio_running(s_running);
	codec_note_audio(0, 4);
	return true;
}

void audio_set_source(audio_source_t src)
{
	if (src == AUDIO_SRC_TONE) tone_reset();
	s_source = src;
}

bool audio_running(void)
{
	return s_running;
}

void audio_set_playlist(uint16_t song_count, uint16_t current_idx)
{
	s_song_count = song_count;
	s_cur_song   = current_idx;
}

void audio_load_song(uint32_t block_start, uint32_t block_count)
{
	s_playing          = false;
	s_loop_active      = false;
	s_loop_start_req   = false;
	s_loop_cache_ok    = false;
	s_loop_pf_dirty    = false;
	s_song_block_start = block_start;
	s_song_block_count = block_count;
	s_cur_block        = 0;
	s_pf_pos = s_pf_count = 0;
	s_dec = (struct decoder){0};
	s_oldest = s_reverse_left = 0;
	s_skip_req = s_shuttle = 0;
	s_last_read_us = 0;
	s_hard_stop = true;
	lvl_setup(block_start, block_count);
}

void audio_set_levels_enabled(bool enabled) { s_lvl_enabled = enabled; }

void audio_play(void)  { s_playing = true; }
void audio_pause(void) { s_shuttle = 0; s_playing = false; }
void audio_stop_for_io(void) { audio_pause(); s_hard_stop = true; }
bool audio_busy(void) { return s_playing || s_coasting; }
void audio_shuttle(int dir) { s_shuttle = dir; }
void audio_skip(int dir) { s_skip_req = (dir < 0) ? -1 : 1; }

void audio_loop_start(void)
{
	if (s_song_block_count == 0) return;
	s_loop_start_req = true;
}

void audio_loop_stop(void)
{
	s_loop_start_req = false;
	s_loop_active    = false;
	s_loop_pf_dirty  = true;
}

void audio_loop_change_divider(int direction)
{
	int next = (int)s_loop_div_idx + (direction < 0 ? -1 : 1);
	if (next < 0) next = 0;
	if (next >= (int)LOOP_DIV_COUNT) next = (int)LOOP_DIV_COUNT - 1;
	s_loop_div_idx = (uint8_t)next;
	/* Re-anchor and reload the cache at the new length so the wrap stays
	 * in-RAM and seamless; resolves like the rocker on the feed thread. */
	if (s_loop_active) s_loop_start_req = true;
}

void audio_loop_move(int direction)
{
	(void)direction;
	/* Re-anchor at a decoded block boundary; this is safe for the ADPCM state
	 * and gives the rocker a responsive momentary loop gesture. */
	if (s_loop_active) audio_loop_start();
}

bool audio_loop_active(void) { return s_loop_active; }
uint8_t audio_loop_div_idx(void) { return s_loop_div_idx; }
uint8_t audio_loop_div_count(void) { return LOOP_DIV_COUNT; }

/* Index of stem `stem` in the baked level array at block `blk`, or UINT32_MAX
 * if there is no valid baked level. The caller passes a smooth real-time block
 * estimate (not s_cur_block, which freezes during eMMC reads → choppy meters). */
static uint32_t lvl_index_at(uint32_t blk, int stem)
{
	/* Loop cache reuses the same RAM as the baked-level array. Reading it
	 * while the cache is live (or after a loop until levels are reloaded)
	 * would treat ADPCM bytes as VU peaks. */
	if (!s_lvl_present || !s_lvl_loaded || s_lvl_count < LVL_STEMS || s_loop_cache_ok)
		return 0xFFFFFFFFu;
	uint32_t idx = (blk / LVL_DECIM) * LVL_STEMS + (uint32_t)stem;
	uint32_t last = s_lvl_count - LVL_STEMS + (uint32_t)stem;
	if (idx > last) idx = last;
	return idx;
}

/* Baked level (0..255) of one stem at block `blk`, scaled by its live fader gain
 * so a muted/faded stem dims. For the per-stem track LEDs. */
uint32_t audio_stem_level_at(uint32_t blk, int stem)
{
	if (stem < 0 || stem > 3) return 0;
	uint32_t idx = lvl_index_at(blk, stem);
	if (idx == 0xFFFFFFFFu) return 0;
	uint32_t v = s_lvl_ram[idx];
	return (v * s_stem_gain[stem]) >> 8;   /* 0..255 */
}

/* Overall VU level (0..255) for the pb-LED meter at block `blk`: the four stems
 * summed, each scaled by its fader gain, so the meter tracks the live mix.
 * Falls back to the on-device peak-hold for discs without baked levels. */
uint32_t audio_vu_level_at(uint32_t blk)
{
	if (s_lvl_present && s_lvl_loaded && s_lvl_count >= LVL_STEMS && !s_loop_cache_ok) {
		uint32_t sum = 0;
		for (int s = 0; s < 4; s++) sum += audio_stem_level_at(blk, s);   /* 0..1020 */
		sum >>= 2;                                                        /* 0..255  */
		return sum > 255 ? 255 : sum;
	}
	/* fallback: on-device peak-hold (0..32767), scaled to 0..255.
	 * Also used while the loop cache owns the level RAM. */
	int32_t v = s_peak;
	s_peak = 0;
	v >>= 7;
	return (uint32_t)(v > 255 ? 255 : v);
}

void audio_toggle(void) { s_playing = !s_playing; }

uint32_t audio_cur_block(void) { return s_cur_block; }

uint32_t audio_last_read_us(void) { return s_last_read_us; }

static volatile uint16_t s_dbg_ain0;
static volatile uint16_t s_dbg_ain1;
void audio_dbg_set_ain0(uint16_t v) { s_dbg_ain0 = v; }
void audio_dbg_set_ain1(uint16_t v) { s_dbg_ain1 = v; }

void audio_get_diag(audio_diag_t *d)
{
	if (!d) return;
	d->recoveries  = s_recoveries;
	d->write_fails = s_write_fails;
	d->max_read_us = s_max_read_us;
	d->last_read_us = s_last_read_us;
	d->cur_block   = s_cur_block;
	d->blocks_fed  = s_blocks_fed;
	d->crc_errors  = emmc_crc_errors();
	d->ain0        = s_dbg_ain0;
	d->ain1        = s_dbg_ain1;
}

bool audio_is_playing(void) { return s_playing; }
