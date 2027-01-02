/* Handles from _new/_create/_open go to their _free (NULL ok); pointers must be valid unless a
 * comment says NULL. Frame and loan storage is caller memory, zeroed before first use; an empty
 * one's accessors give NULL/0. A frame keeps its mapping past the channel handle; a commit empties
 * its loan. timeout_ns < 0 waits forever. flux_last_error() is per thread. Callbacks must not
 * unwind. One call at a time per channel: others get *_IN_USE; getters are unchecked, must not
 * overlap; a commit may, not another (all wait after _set_concurrent_publish). A struct with a
 * `size` first is read up to it. flux_watch_*, _open_watched, _stamp_offset*, _layout_register,
 * _arena_scope_*, flux_callback_*, flux_join_*, flux_subscriber_*, _frame_trace_channel, _refused_epoch: not stable. */

#ifndef FLUX_H
#define FLUX_H

#include <stdarg.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <stdlib.h>

#define FLUX_ABI_VERSION 8

#define FLUX_MAX_DIMS 8

#define FLUX_NO_SCHEMA 0

#define FLUX_MAX_LABEL_LEN 240

#define FLUX_MAX_DRAIN 64

#define FLUX_DEFAULT_TICK_NS 100000000

#define FLUX_DEFAULT_TURN_NS 1000000

#define FLUX_DEFAULT_MAX_SUBSCRIBERS 16

// 0: a generated type's own slot, else the untyped size; a count of 0 is bounded by the slot size.
#define FLUX_DEFAULT_SLOT_SIZE 0

#define FLUX_UNTYPED_SLOT_SIZE (8 << 20)

#define FLUX_SLOT_STRING_BYTES 4096

#define FLUX_DEFAULT_SLOT_COUNT 0

#define FLUX_MAX_SUBSCRIBERS 4096

#define FLUX_MAX_AUX_SIZE (32 * 1024)

#define FLUX_NO_STAMP -1

#define FLUX_ARENA_POS 72057594037927936

#define FLUX_GPU_ARENA_POS 144115188075855872

#define FLUX_MAX_GPU_ARENA_BYTES 17179869184

#define FLUX_MEMORY_DEFAULT 0

#define FLUX_MEMORY_PRECOMMIT 1

// Payload pages locked in RAM; PRECOMMIT only reserves them when made.
#define FLUX_MEMORY_LOCK 2

#define FLUX_DTYPE_U8 0

#define FLUX_DTYPE_I8 1

#define FLUX_DTYPE_U16 2

#define FLUX_DTYPE_I16 3

#define FLUX_DTYPE_U32 4

#define FLUX_DTYPE_I32 5

#define FLUX_DTYPE_U64 6

#define FLUX_DTYPE_I64 7

#define FLUX_DTYPE_F16 8

#define FLUX_DTYPE_F32 9

#define FLUX_DTYPE_F64 10

#define FLUX_DTYPE_BF16 11

#define FLUX_IMAGE_NONE 0

#define FLUX_IMAGE_BGRA8 1

#define FLUX_IMAGE_RGBA8 2

#define FLUX_IMAGE_MONO8 3

#define FLUX_IMAGE_MONO16 4

#define FLUX_IMAGE_NV12 5

#define FLUX_IMAGE_UYVY 6

#define FLUX_IMAGE_YUYV 7

#define FLUX_RELEASE_WAIT 0

#define FLUX_RELEASE_DEFERRED 1

#define FLUX_ALLOC_ARENA 0

#define FLUX_ALLOC_SLOT 1

#define FLUX_GROWTH_POWER_OF_TWO 0

#define FLUX_GROWTH_BEST_FIT 1

#define FLUX_GROWTH_STATIC 2

#define FLUX_IMAGE_SLOTS_AUTO 0

#define FLUX_IMAGE_SLOTS_OFF 1

#define FLUX_IMAGE_SLOTS_ON 2

// This and `flux_published` gain values without an ABI bump: treat an unknown one as an error.
enum flux_status
#if defined(__cplusplus) || __STDC_VERSION__ >= 202311L
  : int32_t
#endif // defined(__cplusplus) || __STDC_VERSION__ >= 202311L
 {
  FLUX_OK = 0,
  FLUX_INVALID_ARGUMENT = 1,
  FLUX_MISMATCH = 2,
  // Not there yet (no publisher). Retrying may help.
  FLUX_NOT_READY = 3,
  FLUX_PUBLISHER_EXISTS = 4,
  FLUX_SUBSCRIBERS_FULL = 5,
  FLUX_UNSUPPORTED = 6,
  // A callback returned failure; the caller kept its own error.
  FLUX_CALLBACK = 7,
  FLUX_IO = 8,
  FLUX_IN_USE = 9,
  // The output buffer is too small; the size it needs was written.
  FLUX_BUFFER_TOO_SMALL = 10,
  FLUX_NO_FRAME = 11,
};
#ifndef __cplusplus
#if __STDC_VERSION__ >= 202311L
typedef enum flux_status flux_status;
#else
typedef int32_t flux_status;
#endif // __STDC_VERSION__ >= 202311L
#endif // __cplusplus

enum flux_published
#if defined(__cplusplus) || __STDC_VERSION__ >= 202311L
  : int32_t
#endif // defined(__cplusplus) || __STDC_VERSION__ >= 202311L
 {
  FLUX_PUBLISHED_OK = 0,
  // An unknown dtype, or a commit of an empty loan (already committed or aborted).
  FLUX_PUBLISHED_INVALID_ARGUMENT = 1,
  FLUX_PUBLISHED_IN_USE = 9,
  FLUX_PUBLISHED_BACKPRESSURE = 16,
  FLUX_PUBLISHED_TOO_LARGE = 17,
  FLUX_PUBLISHED_NOT_PUBLISHER = 18,
  // The stream could not be waited for; the slot is held (`flux_channel_set_fence_timeout`).
  FLUX_PUBLISHED_FENCE_FAILED = 19,
  FLUX_PUBLISHED_GPU_WEDGED = 20,
};
#ifndef __cplusplus
#if __STDC_VERSION__ >= 202311L
typedef enum flux_published flux_published;
#else
typedef int32_t flux_published;
#endif // __STDC_VERSION__ >= 202311L
#endif // __cplusplus

enum flux_route
#if defined(__cplusplus) || __STDC_VERSION__ >= 202311L
  : int32_t
#endif // defined(__cplusplus) || __STDC_VERSION__ >= 202311L
 {
  FLUX_ROUTE_NONE = 0,
  FLUX_ROUTE_SHM_DIRECT = 1,
  FLUX_ROUTE_SHM_REGISTERED = 2,
  FLUX_ROUTE_DEVICE_HANDLE = 3,
};
#ifndef __cplusplus
#if __STDC_VERSION__ >= 202311L
typedef enum flux_route flux_route;
#else
typedef int32_t flux_route;
#endif // __STDC_VERSION__ >= 202311L
#endif // __cplusplus

typedef struct flux_announcement flux_announcement;

typedef struct flux_channel flux_channel;

typedef struct flux_executor flux_executor;

// Stop, interrupt and wake from any thread. Outlives its executor: the calls then do nothing.
typedef struct flux_handle flux_handle;

// Which frames of a join go together; the caller holds them. One thread, but for `read_stats`.
typedef struct flux_join flux_join;

typedef struct flux_schema flux_schema;

typedef struct flux_schemas flux_schemas;

// A CUDA stream declared on channels; NULL where a function takes one means a host channel.
typedef struct flux_stream flux_stream;

// One thread attaches and takes; `_read_stats`, `_set_*` and `_release_mode` from any.
typedef struct flux_subscriber flux_subscriber;

typedef struct flux_topic_list flux_topic_list;

// A subscription's hold on a signpost while it has no publisher.
typedef struct flux_watch flux_watch;

// A loan's arena: `channel` null for none, `base` null until made. A claim frees what it gave.
typedef struct flux_arena {
  uint8_t *base;
  size_t size;
  const void *channel;
  uint32_t slot;
  bool gpu;
} flux_arena;

// A claimed slot in caller memory, never copied. End it with `flux_loan_abort`, after a commit too.
typedef struct flux_loan {
  uint64_t opaque[32];
} flux_loan;

// A borrowed frame in caller memory, never copied. A move copies the bytes and zeroes the source.
typedef struct flux_frame {
  uint64_t opaque[32];
} flux_frame;

typedef struct flux_gpu_block {
  uint64_t off;
  uint64_t len;
  const uint8_t *host;
  uint64_t device;
} flux_gpu_block;

// A frame's fields across `PCIe`: the GPU arena (0: none), the frame on the device, copied blocks.
typedef struct flux_gpu_arena {
  uint64_t device;
  const uint8_t *host;
  size_t size;
  uint64_t frame;
  const struct flux_gpu_block *blocks;
  size_t count;
} flux_gpu_arena;

// A publisher's settings. A size or count of 0 is the default for `alloc` (`FLUX_ALLOC_*`).
typedef struct flux_publisher_config {
  uint32_t size;
  int32_t alloc;
  uint32_t slot_size;
  uint32_t slot_count;
  uint32_t max_slot_size;
  uint32_t max_slot_count;
  uint32_t max_subscribers;
  uint32_t aux_size;
  // Slots get memory once a subscriber attaches (`FLUX_ALLOC_SLOT` and GPU memory channels).
  bool alloc_on_subscriber;
  // `FLUX_IMAGE_SLOTS_*`: integrated-GPU slots, each a dmabuf engines read; only ON makes them.
  int32_t image_slots;
  // `FLUX_IMAGE_*`: image slots in this format, the slot size defaulting to one frame.
  uint32_t image_encoding;
  uint32_t image_width;
  uint32_t image_height;
  int32_t growth;
} flux_publisher_config;

// `replay` 0 is volatile, N is `transient_local(N)`.
typedef struct flux_qos {
  uint32_t depth;
  uint32_t replay;
  uint32_t max_borrow;
} flux_qos;

// Good while its frame (read-only) or loan lives, all 0 without one. `device_type` is `DLPack`'s:
// CPU 1, CUDA 2 (a `host_ptr` is then another copy), CUDA host 3 (the device reads it in place).
typedef struct flux_memory {
  int32_t device_type;
  int32_t device_id;
  uint8_t *host_ptr;
  uint64_t device_ptr;
  size_t size;
} flux_memory;

// A frame's planes in an image slot. `pitch` is the row length, the `step` a message carries.
typedef struct flux_image_layout {
  uint32_t encoding;
  uint32_t planes;
  uint32_t width[4];
  uint32_t height[4];
  uint32_t pitch[4];
  uint32_t offset[4];
  uint32_t bytes;
} flux_image_layout;

// Same bytes as the frame header in shared memory; `dtype` is a `FLUX_DTYPE_*`.
typedef struct flux_frame_meta {
  uint8_t ndim;
  uint8_t dtype;
  uint16_t aux_len;
  uint32_t itemsize;
  uint64_t nbytes;
  uint64_t shape[FLUX_MAX_DIMS];
} flux_frame_meta;

typedef struct flux_refused {
  uint64_t max_borrow;
  uint64_t no_reader;
  uint64_t contended;
  uint64_t bad_frame;
  uint64_t fence;
} flux_refused;

typedef struct flux_fence_wait {
  uint64_t commit_ns;
  uint64_t commit_waits;
  uint64_t commit_max_ns;
  uint64_t release_ns;
  uint64_t release_waits;
  uint64_t release_max_ns;
} flux_fence_wait;

// Needs `attach`, `deliver_one` (1 done, 0 not, <0 failed), `channel`. `drop` runs exactly once.
typedef struct flux_source {
  uint32_t size;
  void *ctx;
  int32_t (*attach)(void *ctx);
  int32_t (*deliver_one)(void *ctx);
  // NULL until attached and after an orphaned channel is dropped. Valid until the next call.
  const struct flux_channel *(*channel)(void *ctx);
  void (*drop)(void *ctx);
  // Optional: while `channel` is NULL, the watch the last attach armed. Without, 100 ms retries.
  const struct flux_watch *(*watch)(void *ctx);
  // The handle `flux_trace_endpoint_init` named this source's endpoint by, or NULL.
  const void *endpoint;
  // Optional: `CLOCK_MONOTONIC` ns to call `deliver_one` at, frame or not; negative for none.
  int64_t (*due)(void *ctx);
} flux_source;

// 0 is success; anything else ends the spin with `FLUX_CALLBACK`.
typedef int32_t (*flux_hook)(void *ctx);

typedef struct flux_gpu_platform {
  flux_route route;
  int32_t device;
  bool integrated;
  bool pageable_access;
  bool host_register;
  bool vmm;
  bool posix_fd_handle;
} flux_gpu_platform;

typedef struct flux_join_stats {
  uint64_t sets;
  uint64_t timed_out;
  uint64_t without_publisher;
  uint64_t late;
  uint64_t no_key;
} flux_join_stats;

typedef struct flux_manifest_entry {
  const char *signpost;
  // The exact key; NULL or "" when the caller has none.
  const char *key;
  const char *label;
  bool publisher;
} flux_manifest_entry;

typedef struct flux_channel_stats {
  bool live;
  uint32_t slot_size;
  uint32_t slot_count;
  uint32_t max_subscribers;
  uint32_t storage_kind;
  uint32_t epoch;
  uint64_t fingerprint;
  uint64_t publish_seq;
  int32_t waiters;
} flux_channel_stats;

typedef struct flux_endpoint_info {
  uint32_t pid;
  bool publisher;
  const char *label;
} flux_endpoint_info;

typedef struct flux_topic_info {
  const char *signpost;
  const char *key;
  uint64_t fingerprint;
  bool key_exact;
  const struct flux_endpoint_info *endpoints;
  size_t endpoint_count;
} flux_topic_info;

typedef struct flux_subscriber_stats {
  bool attached;
  uint32_t attach_generation;
  uint64_t lost;
  uint64_t resizes;
  uint32_t slot_size;
  uint32_t slot_count;
  uint32_t aux_size;
  struct flux_refused refused;
  uint64_t fence_failed;
  struct flux_fence_wait fence_wait;
} flux_subscriber_stats;

#ifdef __cplusplus
extern "C" {
#endif // __cplusplus

uint32_t flux_abi_version(void);

struct flux_arena flux_loan_arena(const struct flux_loan *l);

uint8_t *flux_arena_alloc(const struct flux_arena *h, size_t bytes, size_t align, uint64_t *off);

uint64_t flux_arena_alloc_device(const struct flux_arena *h,
                                 size_t bytes,
                                 size_t align,
                                 uint64_t *off);

bool flux_arena_adopt(const struct flux_arena *h,
                      const uint8_t *p,
                      size_t bytes,
                      void (*release)(void*),
                      void *ctx,
                      uint64_t *off);

// The arena the frame names, read-only while the frame lives; null for none.
const uint8_t *flux_frame_arena(const struct flux_frame *v, size_t *size);

bool flux_frame_gpu_arena(const struct flux_frame *v, struct flux_gpu_arena *out);

// Routes this thread's allocations to the arena under the hook until `flux_arena_scope_leave`.
bool flux_arena_scope_enter(void);

void flux_arena_scope_leave(void);

flux_status flux_channel_new(uint32_t slot_size, uint32_t slot_count, struct flux_channel **out);

struct flux_publisher_config flux_publisher_config_default(void);

// The publisher of signpost `name`, with its settings in `config` and `FLUX_MEMORY_*` `memory`.
flux_status flux_channel_create(const char *name,
                                const struct flux_publisher_config *config,
                                uint64_t fingerprint,
                                int32_t memory,
                                const struct flux_stream *stream,
                                struct flux_channel **out);

flux_status flux_watch_open(const char *name, struct flux_watch **out);

void flux_watch_free(struct flux_watch *w);

uint32_t flux_watch_epoch(const struct flux_watch *w);

uint32_t flux_watch_arm(const struct flux_watch *w);

uint32_t flux_watch_armed(const struct flux_watch *w);

bool flux_watch_wait(const struct flux_watch *w, int64_t timeout_ns);

// After a first success through `w`, starts at its publisher's oldest frame. `w` is not kept.
flux_status flux_channel_open_watched(const struct flux_watch *w,
                                      uint64_t fingerprint,
                                      struct flux_qos q,
                                      int32_t memory,
                                      const struct flux_stream *stream,
                                      struct flux_channel **out);

struct flux_qos flux_qos_default(void);

// A subscriber of signpost `name`. `FLUX_NOT_READY` until a publisher is up.
flux_status flux_channel_open(const char *name,
                              uint64_t fingerprint,
                              int32_t memory,
                              const struct flux_stream *stream,
                              struct flux_channel **out);

void flux_channel_free(struct flux_channel *ch);

flux_published flux_channel_publish(struct flux_channel *ch, const uint8_t *data, size_t len);

flux_published flux_channel_publish_typed(struct flux_channel *ch,
                                          const uint8_t *data,
                                          size_t len,
                                          uint8_t dtype,
                                          const uint64_t *shape_,
                                          size_t ndim);

// The whole slot as one u8 run, OK with a slot in `out`. `BACKPRESSURE` when none is free.
flux_published flux_channel_loan(struct flux_channel *ch, struct flux_loan *out);

// The shape is checked at commit.
flux_published flux_channel_loan_typed(struct flux_channel *ch,
                                       uint8_t dtype,
                                       const uint64_t *shape_,
                                       size_t ndim,
                                       struct flux_loan *out);

uint8_t *flux_loan_data(struct flux_loan *l, size_t *capacity);

uint8_t *flux_loan_aux(struct flux_loan *l, size_t *capacity);

// Bytes of the aux region the frame carries; past its capacity, the commit is `TOO_LARGE`.
void flux_loan_set_aux_len(struct flux_loan *l, size_t len);

void *flux_loan_stream(const struct flux_loan *l);

uint64_t flux_loan_device_ptr(const struct flux_loan *l);

struct flux_memory flux_loan_memory(const struct flux_loan *l);

// False but in an image slot with a declared format.
bool flux_loan_image_layout(const struct flux_loan *l, struct flux_image_layout *out);

// The slot's dmabuf, owned by the channel; -1 but in an image slot.
int32_t flux_loan_dmabuf_fd(const struct flux_loan *l);

bool flux_loan_copy_from(struct flux_loan *l, size_t at, const uint8_t *src, size_t n);

flux_published flux_loan_commit(struct flux_loan *l);

// Shrinks a one-dimensional loan to `nbytes`.
flux_published flux_loan_commit_len(struct flux_loan *l, size_t nbytes);

// Ends the loan (its slot's old frame is gone either way) or the mapping a commit kept.
void flux_loan_abort(struct flux_loan *l);

bool flux_loan_valid(const struct flux_loan *l);

// OK with the oldest frame newer than the cursor in `out`, else `NO_FRAME`; `out` is released first.
flux_status flux_channel_take(struct flux_channel *ch,
                              struct flux_frame *out);

flux_status flux_channel_take_blocking(struct flux_channel *ch,
                                       int64_t timeout_ns,
                                       struct flux_frame *out);

const uint8_t *flux_frame_data(const struct flux_frame *v, size_t *len);

bool flux_frame_copy_to(const struct flux_frame *v, size_t at, uint8_t *dst, size_t n);

const uint8_t *flux_frame_aux(const struct flux_frame *v, size_t *len);

void *flux_frame_stream(const struct flux_frame *v);

// The frame's device address, 0 when the channel declared no stream.
uint64_t flux_frame_device_ptr(const struct flux_frame *v);

struct flux_memory flux_frame_memory(const struct flux_frame *v);

bool flux_frame_image_layout(const struct flux_frame *v, struct flux_image_layout *out);

int32_t flux_frame_dmabuf_fd(const struct flux_frame *v);

// Points into `v`, so moving the frame moves it. Size a typed read from `dtype`, not `itemsize`.
const struct flux_frame_meta *flux_frame_get_meta(const struct flux_frame *v);

uint64_t flux_frame_ticket(const struct flux_frame *v);

// The channel as trace events name it (`flux/trace.h`), NULL for an empty frame.
const void *flux_frame_trace_channel(const struct flux_frame *v);

// The frame's `header.stamp` in ns in `out`; false if it has none in host memory, or it is < 0.
bool flux_frame_stamp_ns(const struct flux_frame *v, uint64_t *out);

// `CLOCK_MONOTONIC` at commit.
uint64_t flux_frame_publish_ns(const struct flux_frame *v);

void flux_frame_release(struct flux_frame *v);

bool flux_frame_valid(const struct flux_frame *v);

flux_status flux_channel_set_qos(struct flux_channel *ch, struct flux_qos q);

struct flux_qos flux_channel_qos(const struct flux_channel *ch);

struct flux_refused flux_channel_refused(const struct flux_channel *ch);

// Commits and releases that could not wait for the stream; each holds its slot (see `flux_channel_set_fence_timeout`).
uint64_t flux_channel_fence_failed(const struct flux_channel *ch);

struct flux_fence_wait flux_channel_fence_wait(const struct flux_channel *ch);

// 0 = no bound (default). One that runs out is a failed fence until its work is done.
void flux_channel_set_fence_timeout(const struct flux_channel *ch, uint64_t ns);

// With `on`, a commit inside a flux executor's callback is published when the callback returns.
flux_status flux_channel_set_commit_after_callback(struct flux_channel *ch, bool on);

flux_status flux_channel_set_concurrent_publish(struct flux_channel *ch, bool on);

// `FLUX_RELEASE_DEFERRED`: a release returns at once; its slot goes back once the device is done.
flux_status flux_channel_set_release_mode(const struct flux_channel *ch, int32_t mode);

// Orders the frame's channel stream after what `s` queued so far, on the device, not the host.
bool flux_frame_after(const struct flux_frame *v, const struct flux_stream *s);

// Orders what `s` queues next after the frame's channel stream so far, on the device.
bool flux_frame_before(const struct flux_frame *v, const struct flux_stream *s);

// The payload is device memory: frames and loans have no host bytes.
bool flux_channel_device_backed(const struct flux_channel *ch);

bool flux_channel_ready(const struct flux_channel *ch);

bool flux_channel_can_borrow(const struct flux_channel *ch);

uint64_t flux_channel_lost(const struct flux_channel *ch);

uint64_t flux_channel_dropped(const struct flux_channel *ch);

// Live subscriber processes of a publisher's channel; 0 on a subscriber's channel.
uint32_t flux_channel_subscriber_count(const struct flux_channel *ch);

uint32_t flux_channel_attach_generation(const struct flux_channel *ch);

// How often a subscriber followed its publisher to larger slots; frames not taken count in lost.
uint64_t flux_channel_resizes(const struct flux_channel *ch);

// Why takes find nothing until the publisher restarts: it refused us, or a slot missed our policy.
flux_status flux_channel_attach_status(struct flux_channel *ch);

uint32_t flux_channel_refused_epoch(const struct flux_channel *ch);

bool flux_channel_orphaned(const struct flux_channel *ch);

bool flux_channel_inherited(const struct flux_channel *ch);

uint32_t flux_channel_slot_size(const struct flux_channel *ch);

uint32_t flux_channel_slot_count(const struct flux_channel *ch);

uint32_t flux_channel_aux_size(const struct flux_channel *ch);

bool flux_channel_payload_readonly(const struct flux_channel *ch);

bool flux_channel_pages_committed(const struct flux_channel *ch);

bool flux_channel_pages_locked(const struct flux_channel *ch);

void flux_stamp_offset_register(uint64_t fingerprint, int32_t stamp_offset);

// `FLUX_NO_STAMP` for a fingerprint nothing registered.
int32_t flux_stamp_offset(uint64_t fingerprint);

// A generated type's fingerprint and scalar block: its stream publishers' host slots, its slot size.
void flux_layout_register(uint64_t fingerprint,
                          uint32_t scalar_bytes);

flux_status flux_signpost_name(const char *key,
                               uint64_t fingerprint,
                               char *out,
                               size_t cap,
                               size_t *len);

// `FLUX_UNSUPPORTED` below Linux 5.16, which has no `futex_waitv`, and where seccomp forbids it.
flux_status flux_executor_new(struct flux_executor **out);

void flux_executor_free(struct flux_executor *ex);

// Equal priorities start in registration order, then take turns. Not while spinning. At most 127.
flux_status flux_executor_add(struct flux_executor *ex,
                              const struct flux_source *src,
                              int32_t priority);

size_t flux_executor_size(struct flux_executor *ex);

flux_status flux_executor_set_pass_budget(struct flux_executor *ex, uint32_t n);

uint32_t flux_executor_pass_budget(struct flux_executor *ex);

// Work the next pass would find, read without a syscall.
bool flux_executor_ready(struct flux_executor *ex);

// The last pass may have left frames (its budget, a yield, a failed callback): skip the next wait.
bool flux_executor_has_more(struct flux_executor *ex);

flux_status flux_executor_on_pass(struct flux_executor *ex, flux_hook f, void *ctx);

flux_status flux_executor_fd(struct flux_executor *ex, int32_t *out);

flux_status flux_executor_dispatch(struct flux_executor *ex, size_t *delivered);

// `yield_now` is asked between callbacks, never before the first.
flux_status flux_executor_dispatch_yielding(struct flux_executor *ex,
                                            bool (*yield_now)(void *ctx),
                                            void *ctx,
                                            size_t *delivered);

// Must never overlap a dispatch. A source no word wakes for (an attached one) cuts it to 100 ms.
flux_status flux_executor_wait_for_work(struct flux_executor *ex, int64_t timeout_ns);

flux_status flux_executor_spin(struct flux_executor *ex, int64_t tick_ns);

// Also ends once `*run` is atomically set false. `run` must outlive the call.
flux_status flux_executor_spin_while(struct flux_executor *ex, bool *run, int64_t tick_ns);

void flux_executor_clear_interrupt(struct flux_executor *ex);

struct flux_handle *flux_executor_handle(struct flux_executor *ex);

void flux_handle_free(struct flux_handle *h);

bool flux_callback_begin(void);

void flux_callback_end(bool completed);

// Held if no spin is running yet, so a stop racing the start of a spin is not lost.
void flux_handle_stop(const struct flux_handle *h);

// Ends the current wait, not the loop: `spin` runs `on_pass` and goes on.
void flux_handle_interrupt(const struct flux_handle *h);

// Breaks the wait so a pass runs; with nothing ready, `spin` waits on.
void flux_handle_wake(const struct flux_handle *h);

bool flux_handle_is_spinning(const struct flux_handle *h);

flux_status flux_stream_create(struct flux_stream **out);

// The caller's `CUstream`, outliving its channels and views; NULL is `FLUX_INVALID_ARGUMENT`.
flux_status flux_stream_from_native(void *native, struct flux_stream **out);

void flux_stream_free(struct flux_stream *s);

void *flux_stream_native(const struct flux_stream *s);

int32_t flux_stream_device(const struct flux_stream *s);

// `FLUX_INVALID_ARGUMENT` for `CU_STREAM_PER_THREAD`, which no channel takes.
flux_status flux_stream_check_channel(const struct flux_stream *s);

// Until all work queued on the stream so far has run; false if the wait failed.
bool flux_stream_wait(const struct flux_stream *s);

// Fills `out` always; `FLUX_UNSUPPORTED` (reason in `flux_last_error()`) for no route.
flux_status flux_gpu_probe(int32_t device, struct flux_gpu_platform *out);

// The sticky `CUresult` after which every GPU channel refuses until a restart; 0 while none.
int32_t flux_gpu_wedged(void);

// Checks every join's arguments; only one by key calls the rest. A negative timeout is none.
flux_status flux_join_create(size_t each,
                             size_t latest,
                             bool by_key,
                             int64_t tolerance_ns,
                             int64_t timeout_ns,
                             struct flux_join **out);

void flux_join_free(struct flux_join *j);

bool flux_join_wants(const struct flux_join *j, size_t i);

// False for a late frame, to be dropped: its set, or a later one, has run.
bool flux_join_offer(struct flux_join *j, size_t i, uint64_t key, uint64_t publish_ns);

// Whether a set runs now; `up` (must not call the join) says if input `i` has a publisher.
bool flux_join_ready(struct flux_join *j, uint64_t now_ns, bool (*up)(void *ctx,
                                                                      size_t i,
                                                                      bool probe), void *ctx);

bool flux_join_in_set(const struct flux_join *j, size_t i);

// The set's frames were moved out, or a join without a key ran.
void flux_join_ran(struct flux_join *j);

void flux_join_no_key(const struct flux_join *j);

void flux_join_read_stats(const struct flux_join *j, struct flux_join_stats *out);

// As `flux_source.due`.
int64_t flux_join_due(const struct flux_join *j);

// Lists this endpoint until freed. A failure costs visibility only.
flux_status flux_announce(const struct flux_manifest_entry *entry, struct flux_announcement **out);

void flux_announcement_free(struct flux_announcement *a);

// A missing or unreadable channel reads as not live.
flux_status flux_read_channel_stats(const char *signpost, struct flux_channel_stats *out);

// Sorted by signpost; every pointer inside stays valid until `flux_topic_list_free`.
struct flux_topic_list *flux_enumerate_topics(void);

size_t flux_topic_list_size(const struct flux_topic_list *l);

const struct flux_topic_info *flux_topic_list_get(const struct flux_topic_list *l, size_t i);

void flux_topic_list_free(struct flux_topic_list *l);

// Every .msg on `AMENT_PREFIX_PATH` that parses. `FLUX_IO` if a directory is unreadable.
flux_status flux_schemas_load(struct flux_schemas **out);

void flux_schemas_free(struct flux_schemas *s);

size_t flux_schemas_size(const struct flux_schemas *s);

// NULL when no installed type has this fingerprint.
const struct flux_schema *flux_schemas_find(const struct flux_schemas *s, uint64_t fingerprint);

const struct flux_schema *flux_schemas_find_gpu(const struct flux_schemas *s, uint64_t fingerprint);

// The fingerprint of a GPU memory channel of the type `base`: payload `data`, aux the rest.
uint64_t flux_gpu_fingerprint(uint64_t base);

const char *flux_schema_ros_type(const struct flux_schema *s);

// The frame as the ROS message's CDR. `FLUX_MISMATCH` for a frame that does not match.
flux_status flux_schema_cdr_size(const struct flux_schema *s,
                                 const uint8_t *data,
                                 size_t len,
                                 size_t *out);

// `*written` is the CDR size even past `cap`, which is `FLUX_BUFFER_TOO_SMALL` (frames change).
flux_status flux_schema_write_cdr(const struct flux_schema *s,
                                  const uint8_t *data,
                                  size_t len,
                                  uint8_t *out,
                                  size_t cap,
                                  size_t *written);

// The frame with its arena fields (`arena`; `gpu` host copies or NULL) copied in, as `write_cdr`.
flux_status flux_schema_inline_arena(const struct flux_schema *s,
                                     const uint8_t *data,
                                     size_t len,
                                     const uint8_t *arena,
                                     size_t arena_len,
                                     const struct flux_gpu_arena *gpu,
                                     uint8_t *out,
                                     size_t cap,
                                     size_t *written);

// A GPU memory channel's `aux` and `data` as one frame of this type, sized as `write_cdr`.
flux_status flux_schema_with_data(const struct flux_schema *s,
                                  const uint8_t *aux,
                                  size_t aux_len,
                                  const uint8_t *data,
                                  size_t data_len,
                                  uint8_t *out,
                                  size_t cap,
                                  size_t *written);

// Why this thread's last `flux_status` failure failed; valid until the next one.
const char *flux_last_error(void);

flux_status flux_subscriber_create(const char *signpost,
                                   uint64_t fingerprint,
                                   struct flux_qos q,
                                   int32_t memory,
                                   const struct flux_stream *stream,
                                   void (*on_refusal)(void *ctx, const char *why),
                                   void *ctx,
                                   struct flux_subscriber **out);

void flux_subscriber_free(struct flux_subscriber *s);

flux_status flux_subscriber_attach(struct flux_subscriber *s);

flux_status flux_subscriber_attach_served(struct flux_subscriber *s, bool *attached);

flux_status flux_subscriber_take(struct flux_subscriber *s, bool served, struct flux_frame *out);

flux_status flux_subscriber_take_blocking(struct flux_subscriber *s,
                                          int64_t timeout_ns,
                                          bool (*stop)(void *ctx),
                                          void *ctx,
                                          struct flux_frame *out);

flux_status flux_subscriber_require_slots(struct flux_subscriber *s, uint32_t n);

const struct flux_channel *flux_subscriber_channel(const struct flux_subscriber *s);

const struct flux_watch *flux_subscriber_watch(const struct flux_subscriber *s);

bool flux_subscriber_publisher_up(const struct flux_subscriber *s, bool probe);

void flux_subscriber_read_stats(const struct flux_subscriber *s, struct flux_subscriber_stats *out);

void flux_subscriber_set_fence_timeout(const struct flux_subscriber *s, uint64_t ns);

flux_status flux_subscriber_set_release_mode(const struct flux_subscriber *s, int32_t mode);

int32_t flux_subscriber_release_mode(const struct flux_subscriber *s);

#ifdef __cplusplus
}  // extern "C"
#endif  // __cplusplus

#endif  /* FLUX_H */
