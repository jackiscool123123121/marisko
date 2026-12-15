/* Playback position and speed are Q16. A 1x change takes 4096 output
 * frames (85 ms). The position can wrap because the ring divides 65536. */
#define UNITY 65536
#define FAST (5 * UNITY / 2)
#define SLEW 16
#define PCM_MASK (PCM_FRAMES - 1u)
#define SPLICE_AT 1280u
#define FADE_FRAMES 384

/* At 2.5x, read each short phrase at 2^(4/12) = 1.260x (+4 semitones).
 * The difference accumulates as a delay behind the true transport.
 * Periodically crossfade to a similar waveform nearer the playhead.
 * 13545 / 16384 = (2.5 - 2^(4/12)) / (2.5 - 1). */
#define LAG_SCALE 13545u
#define FAST_LAG (((FAST - UNITY) * LAG_SCALE + 8192) >> 14)
BUILD_ASSERT((PCM_FRAMES & PCM_MASK) == 0 && PCM_FRAMES % FRAMES_PER_BLOCK == 0);
BUILD_ASSERT(SPLICE_AT + FADE_FRAMES * 3 / 2 + FRAMES_PER_BLOCK + 2 < PCM_FRAMES);

struct transport {
	int speed;
	uint32_t phase, end;   /* playhead and first undecoded frame */
	uint32_t lag, jump;    /* delayed head and offset to the next one */
	unsigned fade;         /* remaining crossfade frames, 0 when idle */
	bool primed, reverse;
};

/* Compare both channels at 24 positions. The search spans a full
 * cycle even at 88 Hz. Choose one offset for the stereo pair, and
 * refine the best coarse match to the nearest frame. */
#define MATCH_SPAN 192u
#define JUMP_MIN 528u
#define JUMP_MAX 1080u
BUILD_ASSERT(JUMP_MAX + 4 + MATCH_SPAN <= SPLICE_AT);
BUILD_ASSERT(JUMP_MIN - 4 > FADE_FRAMES * FAST_LAG / UNITY);

static __attribute__((optimize("O3"), noinline)) unsigned match_jump(uint32_t phase)
{
	unsigned from = (phase >> 16) - 1;
	unsigned best = JUMP_MAX, score = UINT32_MAX;
	for (unsigned pass = 0; pass < 2; pass++) {
		unsigned step = pass ? 1 : 8;
		unsigned lo = pass ? best - 4 : JUMP_MIN;
		unsigned hi = pass ? best + 4 : JUMP_MAX;
		for (unsigned jump = hi; jump >= lo; jump -= step) {
			unsigned error = 0;
			for (unsigned k = 0; k < MATCH_SPAN; k += 8) {
				const int16_t *a = s_ring + 2 * ((from + k) & PCM_MASK);
				const int16_t *b = s_ring + 2 * ((from + jump + k) & PCM_MASK);
				int dl = a[0] - b[0], dr = a[1] - b[1];
				error += (dl < 0 ? -dl : dl) + (dr < 0 ? -dr : dr);
				if (error >= score) break;
			}
			if (error < score) {
				best = jump;
				score = error;
				if (!score) return best * UNITY;
			}
		}
	}
	return best * UNITY;
}

static inline void stereo_at(uint32_t phase, int *left, int *right)
{
	unsigned i = phase >> 16;
	const int16_t *a = s_ring + 2 * ((i - 1) & PCM_MASK);
	const int16_t *b = s_ring + 2 * (i & PCM_MASK);
	int f = (phase & 65535) >> 1;
	*left = a[0] + (((b[0] - a[0]) * f) >> 15);
	*right = a[1] + (((b[1] - a[1]) * f) >> 15);
}

static inline void crossfade(int *l, int *r, uint32_t next, unsigned remaining)
{
	int next_l, next_r;
	stereo_at(next, &next_l, &next_r);
	int x = (FADE_FRAMES - remaining) * 1024 / FADE_FRAMES;
	int weight = (x * x * (3072 - 2 * x)) >> 20;
	*l += ((next_l - *l) * weight) >> 10;
	*r += ((next_r - *r) * weight) >> 10;
}

/* Constant rate: group frames up to the next decoder or splice boundary
 * so the Cortex-M4 can keep both read positions in registers. */
static __attribute__((optimize("O3"), noinline)) bool fast_block(struct transport *t, int32_t *out)
{
	unsigned left = FRAMES_PER_BLOCK;
	while (left) {
		if ((int32_t)(t->phase - t->end) >= 0) {
			if (!forward_block(s_ring + 2 * ((t->end >> 16) & PCM_MASK))) {
				memset(out, 0, left * 2 * sizeof(*out));
				t->speed = 0;
				t->primed = false;
				return false;
			}
			t->end += FRAMES_PER_BLOCK * UNITY;
		}
		unsigned count = MIN(left, DIV_ROUND_UP(t->end - t->phase, FAST));
		uint32_t read = t->phase - t->lag;
		if (!t->fade && t->lag >= SPLICE_AT * UNITY) {
			t->jump = match_jump(read);
			t->fade = FADE_FRAMES;
		}
		if (t->fade) {
			count = MIN(count, t->fade);
			for (unsigned i = 0; i < count; i++) {
				int l, r;
				stereo_at(read, &l, &r);
				crossfade(&l, &r, read + t->jump, t->fade - i);
				out[2 * i] = l * 256;
				out[2 * i + 1] = r * 256;
				read += FAST - FAST_LAG;
			}
			t->fade -= count;
			if (!t->fade) t->lag -= t->jump;
		} else {
			count = MIN(count, DIV_ROUND_UP(SPLICE_AT * UNITY - t->lag, FAST_LAG));
			for (unsigned i = 0; i < count; i++) {
				int l, r;
				stereo_at(read, &l, &r);
				out[2 * i] = l * 256;
				out[2 * i + 1] = r * 256;
				read += FAST - FAST_LAG;
			}
		}
		t->phase += FAST * count;
		t->lag += FAST_LAG * count;
		left -= count;
		out += 2 * count;
	}
	return true;
}

static __attribute__((optimize("O3"))) bool transport_render(struct transport *t, int32_t *out, int target)
{
	if (target == FAST && t->speed == FAST)
		return fast_block(t, out);
	for (unsigned i = 0; i < FRAMES_PER_BLOCK * CHANNELS; i += 2) {
		if (t->speed < target) t->speed += SLEW;
		if (t->speed > target) t->speed -= SLEW;
		if (!t->speed) {
			if (!target) {
				memset(out + i, 0, (FRAMES_PER_BLOCK * CHANNELS - i) * sizeof(*out));
				return false;
			}
			/* Direction changes pass through zero gain. */
			out[i] = out[i + 1] = 0;
			t->primed = false;
			continue;
		}
		bool reverse = t->speed < 0;
		if (!t->primed || reverse != t->reverse) {
			t->reverse = reverse;
			t->phase = t->end = 0;
			t->lag = t->jump = t->fade = 0;
			s_ring[2 * PCM_MASK] = s_ring[2 * PCM_MASK + 1] = 0;
			t->primed = true;
			s_reverse_left = s_pf_count = s_pf_pos = 0;
		}
		if ((int32_t)(t->phase - t->end) >= 0) {
			int16_t *dest = s_ring + 2 * ((t->end >> 16) & PCM_MASK);
			if (!(reverse ? reverse_block(dest) : forward_block(dest))) {
				memset(out + i, 0, (FRAMES_PER_BLOCK * CHANNELS - i) * sizeof(*out));
				t->speed = 0;
				t->primed = false;
				return false;
			}
			t->end += FRAMES_PER_BLOCK * UNITY;
		}

		int rate = reverse ? -t->speed : t->speed;
		int l, r;
		stereo_at(t->phase - t->lag, &l, &r);
		if (t->lag && !t->fade) {
			if (target <= UNITY && rate <= UNITY + FADE_FRAMES * SLEW) {
				/* Land on the live cursor at the end of the ramp. */
				t->jump = 0;
				t->fade = FADE_FRAMES;
			} else if (t->lag >= SPLICE_AT * UNITY) {
				t->jump = match_jump(t->phase - t->lag);
				t->fade = FADE_FRAMES;
			}
		}
		if (t->fade) {
			uint32_t phase = t->jump ? t->phase - t->lag + t->jump : t->phase;
			crossfade(&l, &r, phase, t->fade);
		}
		if (rate > UNITY)
			t->lag += ((rate - UNITY) * LAG_SCALE + 8192) >> 14;
		if (t->fade && !--t->fade)
			t->lag = t->jump ? t->lag - t->jump : 0;
		int gain = rate < UNITY / 2 ? rate >> 7 : 256;
		out[i] = l * gain;
		out[i + 1] = r * gain;
		if (rate == UNITY && (t->phase & 65535)) {
			int frac = t->phase & 65535;
			int error = frac > UNITY / 2 ? UNITY - frac : -frac;
			rate += CLAMP(error, -128, 128);
		}
		t->phase += rate;
	}
	return true;
}
