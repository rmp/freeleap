/*
 * replay_smoke — CI smoke test for the freeleap C API.
 *
 * Opens fixtures/tiny.flr via fl_context_new_replay, reads the embedded
 * calibration and a few frames, and exits non-zero on any failure.
 *
 * Build (from the repository root):
 *   cargo build -p freeleap-ffi
 *   make -C crates/freeleap-ffi/examples replay_smoke
 * Run:
 *   crates/freeleap-ffi/examples/replay_smoke fixtures/tiny.flr
 */

#include "freeleap.h"

#include <inttypes.h>
#include <stdatomic.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <time.h>

#define WANT_FRAMES 3u
#define WAIT_STEPS_MAX 500 /* x 10 ms = 5 s */
#define EXPECT_W 640u
#define EXPECT_H 120u

typedef struct {
    atomic_uint frames;
    atomic_uint bad_geometry;
} smoke_state;

static void on_frame(const fl_stereo_frame *frame, void *user)
{
    smoke_state *st = (smoke_state *)user;
    if (frame->width != EXPECT_W || frame->height != EXPECT_H ||
        frame->left == NULL || frame->right == NULL)
        atomic_fetch_add(&st->bad_geometry, 1);
    atomic_fetch_add(&st->frames, 1);
}

static int die(const char *what)
{
    fprintf(stderr, "FAIL: %s: %s\n", what, fl_last_error_message());
    return 1;
}

int main(int argc, char **argv)
{
    const char *path = argc > 1 ? argv[1] : "fixtures/tiny.flr";

    fl_context *ctx = NULL;
    if (fl_context_new_replay(path, &ctx) != FL_OK)
        return die("fl_context_new_replay");

    fl_device *dev = NULL;
    if (fl_context_open_first(ctx, &dev) != FL_OK)
        return die("fl_context_open_first");

    /* tiny.flr embeds a calibration blob; reading it must succeed. */
    fl_calibration calib;
    if (fl_device_read_calibration(dev, &calib) != FL_OK)
        return die("fl_device_read_calibration");
    if (!(calib.baseline_mm > 0.0f)) {
        fprintf(stderr, "FAIL: nonsensical baseline %f\n",
                (double)calib.baseline_mm);
        return 1;
    }

    smoke_state st;
    atomic_init(&st.frames, 0);
    atomic_init(&st.bad_geometry, 0);

    fl_stream *stream = NULL;
    if (fl_device_start(dev, EXPECT_W, EXPECT_H, on_frame, &st, &stream) != FL_OK)
        return die("fl_device_start");

    const struct timespec tick = {0, 10 * 1000 * 1000}; /* 10 ms */
    int steps = 0;
    while (atomic_load(&st.frames) < WANT_FRAMES && steps++ < WAIT_STEPS_MAX)
        nanosleep(&tick, NULL);

    fl_stream_stats stats;
    if (fl_stream_get_stats(stream, &stats) != FL_OK)
        return die("fl_stream_get_stats");
    if (fl_stream_stop(stream) != FL_OK)
        return die("fl_stream_stop");

    unsigned frames = atomic_load(&st.frames);
    unsigned bad = atomic_load(&st.bad_geometry);

    fl_device_free(dev);
    fl_context_free(ctx);

    if (frames < WANT_FRAMES) {
        fprintf(stderr, "FAIL: only %u/%u frames within 5 s\n", frames,
                WANT_FRAMES);
        return 1;
    }
    if (bad != 0) {
        fprintf(stderr, "FAIL: %u frames had wrong geometry\n", bad);
        return 1;
    }

    printf("PASS: %u frames %ux%u, baseline %.2f mm, parser ok=%" PRIu64
           " dropped=%" PRIu64 "\n",
           frames, EXPECT_W, EXPECT_H, (double)calib.baseline_mm,
           stats.frames_ok, stats.frames_dropped);
    return 0;
}
