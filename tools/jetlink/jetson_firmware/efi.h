// The few UEFI definitions that hlboot.c needs (UEFI Specification 2.10). No other header, so that it builds anywhere.
#pragma once
typedef unsigned char u8;
typedef unsigned short u16;
typedef unsigned int u32;
typedef unsigned long long u64;
typedef u64 status_t;
typedef void *handle_t;
typedef struct { u32 a; u16 b, c; u8 d[8]; } guid_t;

#define ERR(n) (0x8000000000000000ull | (n))
#define OK 0ull
#define FAILED(s) (((s) >> 63) != 0)
#define NOT_FOUND ERR(14)
#define TOO_SMALL ERR(5)
#define ABORTED ERR(21)

typedef struct { u8 type, subtype, length[2]; } devpath_t;
typedef struct text_out { void *reset; status_t (*print)(struct text_out *, const u16 *); } text_out_t;
typedef struct { u64 header[3]; } table_header_t;

typedef struct file {
  u64 revision;
  status_t (*open)(struct file *, struct file **, const u16 *name, u64 mode, u64 attributes);
  status_t (*close)(struct file *);
  status_t (*remove)(struct file *);
  status_t (*read)(struct file *, u64 *size, void *);
  status_t (*write)(struct file *, u64 *size, const void *);
  status_t (*tell)(struct file *, u64 *);
  status_t (*seek)(struct file *, u64);
  void *get_info, *set_info;
  status_t (*flush)(struct file *);
} file_t;
typedef struct volume { u64 revision; status_t (*open)(struct volume *, file_t **); } volume_t;
typedef struct { u64 size, file_size, physical_size; u8 times[48]; u64 attribute; u16 name[]; } file_info_t;
#define MODE_READ 1ull
#define MODE_WRITE 2ull
#define MODE_CREATE 0x8000000000000000ull
#define ATTRIBUTE_DIRECTORY 0x10ull
#define ATTRIBUTE_SYSTEM 4ull
#define ATTRIBUTE_ARCHIVE 0x20ull

typedef struct {
  u32 revision;
  handle_t parent;
  void *system;
  handle_t device;
  devpath_t *path;
  void *reserved;
  u32 options_size;
  void *options;
} loaded_t;

typedef struct {
  table_header_t header;
  void *tpl[2];
  void *pages[3];
  status_t (*allocate)(u32 type, u64 size, void **);
  status_t (*release)(void *);
  void *events[6];
  void *install[3];
  status_t (*protocol)(handle_t, const guid_t *, void **);
  void *reserved, *notify, *locate_handle;
  status_t (*locate_path)(const guid_t *, devpath_t **, handle_t *);
  void *install_table;
  status_t (*load)(u8 policy, handle_t parent, const devpath_t *, void *source, u64 size, handle_t *);
  status_t (*start)(handle_t, u64 *exit_size, u16 **exit_data);
  void *exit;
  status_t (*unload)(handle_t);
  void *exit_boot, *monotonic;
  status_t (*stall)(u64 microseconds);
  void *watchdog;
  status_t (*connect)(handle_t, handle_t *driver, devpath_t *remaining, u8 recursive);
  void *disconnect, *protocols[4];
  status_t (*handles)(u32 type, const guid_t *, void *key, u64 *count, handle_t **);
  status_t (*locate)(const guid_t *, void *registration, void **);
} boot_t;

typedef struct {
  table_header_t header;
  void *time[4], *virtual_map[2];
  status_t (*get)(const u16 *name, const guid_t *, u32 *attributes, u64 *size, void *);
  void *next_name;
  status_t (*set)(const u16 *name, const guid_t *, u32 attributes, u64 size, const void *);
  void *next_count;
  void (*reset)(u32 type, status_t, u64 size, void *);
} runtime_t;

typedef struct { guid_t guid; void *table; } config_t;
typedef struct {
  table_header_t header;
  u16 *vendor;
  u32 revision;
  handle_t in_handle;
  void *in;
  handle_t out_handle;
  text_out_t *out;
  handle_t error_handle;
  text_out_t *error;
  runtime_t *runtime;
  boot_t *boot;
  u64 config_count;
  config_t *config;
} system_t;

typedef struct { guid_t class_; u32 type, version, lowest, flags, last_version, last_status; } resource_t;
typedef struct { u32 count, limit; u64 version; resource_t entries[]; } resources_t;

_Static_assert(sizeof(table_header_t) == 24 && sizeof(resource_t) == 40, "layout");
_Static_assert(__builtin_offsetof(file_info_t, name) == 80 && __builtin_offsetof(loaded_t, options) == 56, "layout");
#define SLOT(type, member) ((__builtin_offsetof(type, member) - 24) / 8)
_Static_assert(SLOT(boot_t, allocate) == 5 && SLOT(boot_t, protocol) == 16 && SLOT(boot_t, locate_path) == 20 && SLOT(boot_t, load) == 22 &&
               SLOT(boot_t, start) == 23 && SLOT(boot_t, unload) == 25 && SLOT(boot_t, stall) == 28 && SLOT(boot_t, connect) == 30 &&
               SLOT(boot_t, handles) == 36 && SLOT(boot_t, locate) == 37, "boot services");
_Static_assert(SLOT(runtime_t, get) == 6 && SLOT(runtime_t, set) == 8 && SLOT(runtime_t, reset) == 10, "runtime services");
_Static_assert(__builtin_offsetof(system_t, out) == 64 && __builtin_offsetof(system_t, runtime) == 88 && __builtin_offsetof(system_t, config) == 112, "system");
