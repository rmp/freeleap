/*
 * replay_demo — open a .flr recording through the freeleap C API, stream a
 * handful of frames and print the frame count plus per-frame FNV-1a
 * checksums of the left/right images.
 *
 * Build (from the repository root):
 *   cargo build -p freeleap-ffi
 *   make -C crates/freeleap-ffi/examples replay_demo
 * Run:
 *   crates/freeleap-ffi/examples/replay_demo fixtures/sample-640x120.flr
 */

#include "freeleap.h"

#include <inttypes.h>
#include <stdatomic.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <time.h>

#define WANT_FRAMES 10u
#define WAIT_STEPS_MAX 500 /* x 10 ms = 5 s */

typedef struct {
    atomic_uint frames;
} demo_state;

static uint32_t fnv1a(const uint8_t *data, size_t len)
{
    uint32_t hash = 2166136261u;
    for (size_t i = 0; i < len; i++) {
        hash ^= data[i];
        hash *= 16777619u;
    }
    return hash;
}

/* Invoked on freeleap's stream thread; frame pointers are valid only for
 * the duration of this call. */
static void on_frame(const fl_stereo_frame *frame, void *user)
{
    demo_state *st = (demo_state *)user;
    unsigned n = atomic_fetch_add(&st->frames, 1);
    if (n < WANT_FRAMES) {
        size_t len = (size_t)frame->width * frame->height;
        printf("frame %2u  %" PRIu32 "x%" PRIu32
               "  left=%08" PRIx32 " right=%08" PRIx32
               "  exposure=%u gain=%u dark=%u\n",
               n, frame->width, frame->height,
               fnv1a(frame->left, len), fnv1a(frame->right, len),
               (unsigned)frame->exposure, (unsigned)frame->gain,
               (unsigned)frame->dark_frame_label);
    }
}

static int die(const char *what)
{
    fprintf(stderr, "%s failed: %s\n", what, fl_last_error_message());
    return 1;
}

int main(int argc, char **argv)
{
    const char *path = argc > 1 ? argv[1] : "fixtures/sample-640x120.flr";

    fl_context *ctx = NULL;
    if (fl_context_new_replay(path, &ctx) != FL_OK)
        return die("fl_context_new_replay");

    size_t count = 0;
    if (fl_context_list_devices(ctx, NULL, 0, &count) != FL_OK)
        return die("fl_context_list_devices");
    printf("replay %s: %zu device(s)\n", path, count);

    fl_device *dev = NULL;
    if (fl_context_open_first(ctx, &dev) != FL_OK)
        return die("fl_context_open_first");

    fl_device_info info;
    if (fl_device_get_info(dev, &info) != FL_OK)
        return die("fl_device_get_info");
    printf("device: %s (%04x:%04x) via %s\n", info.model_name,
           (unsigned)info.vid, (unsigned)info.pid, info.backend_id);

    fl_calibration calib;
    if (fl_device_read_calibration(dev, &calib) == FL_OK)
        printf("calibration: baseline %.2f mm, focal L %.2f / R %.2f px\n",
               (double)calib.baseline_mm, (double)calib.left.focal,
               (double)calib.right.focal);
    else
        printf("calibration: unavailable (%s)\n", fl_last_error_message());

    demo_state st;
    atomic_init(&st.frames, 0);

    fl_stream *stream = NULL;
    if (fl_device_start(dev, 640, 120, on_frame, &st, &stream) != FL_OK)
        return die("fl_device_start");

    /* The replay backend loops the recording forever, paced to the mode's
     * frame rate; wait (bounded) until enough frames have arrived. */
    const struct timespec tick = {0, 10 * 1000 * 1000}; /* 10 ms */
    int steps = 0;
    while (atomic_load(&st.frames) < WANT_FRAMES && steps++ < WAIT_STEPS_MAX)
        nanosleep(&tick, NULL);

    fl_stream_stats stats;
    if (fl_stream_get_stats(stream, &stats) != FL_OK)
        return die("fl_stream_get_stats");
    if (fl_stream_stop(stream) != FL_OK)
        return die("fl_stream_stop");

    unsigned delivered = atomic_load(&st.frames);
    printf("frames delivered: %u (parser: ok=%" PRIu64 " dropped=%" PRIu64
           " payload_errors=%" PRIu64 ")\n",
           delivered, stats.frames_ok, stats.frames_dropped,
           stats.payload_errors);

    fl_device_free(dev);
    fl_context_free(ctx);

    if (delivered < WANT_FRAMES) {
        fprintf(stderr, "timed out: only %u frames in 5 s\n", delivered);
        return 1;
    }
    return 0;
}
