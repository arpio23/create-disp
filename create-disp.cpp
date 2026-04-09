#include <iostream>
#include <sstream>
#include <fstream>
#include <vector>
#include <unordered_map>
#include <map>
#include <memory>
#include <atomic>
#include <thread>
#include <chrono>
#include <cstring>
#include <cmath>
#include <cassert>
#include <algorithm>

#include <dirent.h>
#include <fcntl.h>
#include <unistd.h>
#include <cerrno>
#include <csignal>
#include <sys/ioctl.h>

#include <xf86drm.h>
#include <sync/sync.h>

#include <systemd/sd-daemon.h>

#include <hybris/hwc2/hwc2_compatibility_layer.h>
#include <hybris/gralloc/gralloc.h>
#include <hybris/platforms/common/windowbuffer.h>

#define DRM_EVDI_CONNECT   0x00
#define DRM_EVDI_POLL      0x04
#define DRM_EVDI_GET_FD    0x05
#define DRM_EVDI_FLIPPED   0x0E

#define DRM_IOCTL_EVDI_CONNECT DRM_IOWR(DRM_COMMAND_BASE + \
        DRM_EVDI_CONNECT, struct drm_evdi_connect)

#define DRM_IOCTL_EVDI_POLL DRM_IOWR(DRM_COMMAND_BASE + \
        DRM_EVDI_POLL, struct drm_evdi_poll)

#define DRM_IOCTL_EVDI_GET_FD DRM_IOWR(DRM_COMMAND_BASE + \
        DRM_EVDI_GET_FD, struct drm_evdi_get_fd)

#define DRM_IOCTL_EVDI_FLIPPED DRM_IOW(DRM_COMMAND_BASE + \
        DRM_EVDI_FLIPPED, struct drm_evdi_flipped)

struct drm_evdi_flipped {
    __u32 display_id;
};

struct drm_evdi_connect {
        int32_t connected;
        int32_t dev_index;
        uint32_t width;
        uint32_t height;
        uint32_t refresh_rate;
        uint32_t display_id;
};

enum poll_event_type {
    none,
    disp_pwr,
    destroy_buf,
    swap_to
};

struct drm_evdi_get_fd {
    int display_id;
    int buffer_id;
    int num_fds;
    int fds[4];
};

struct drm_evdi_poll {
    poll_event_type event;
    int poll_id;
    void *data;
};

struct Display {
    int display_id = -1;
    int width = 0;
    int height = 0;
    uint32_t stride = 0;
    hwc2_compat_display_t* hwcDisplay = nullptr;
    hwc2_compat_layer_t* layer = nullptr;
    bool powerOn = false;
};

struct BufferEntry {
    RemoteWindowBuffer* rwb = nullptr;
    native_handle_t* handle = nullptr;
};

int drm_fd;
hwc2_compat_device_t* hwcDevice;
static constexpr size_t kExpectedHandles = 10;

static const int kMaxDriverDisplays = 5;
static std::unordered_map<int, BufferEntry> g_buffers;
static std::unordered_map<long long, int> g_hwc_to_drv;
static std::unordered_map<int, long long> g_drv_to_hwc;
static std::vector<int> g_free_drv_ids;
static volatile bool drm_ready = false;

static std::unordered_map<int, Display> g_displays;

// Poll thread
static std::thread g_poll_thread;
static std::atomic<bool> g_running{true};

static constexpr int kRwbUsage =
    GRALLOC_USAGE_HW_TEXTURE |
    GRALLOC_USAGE_HW_RENDER |
    GRALLOC_USAGE_HW_COMPOSER;

static inline Display& get_or_create_display(int display_id) {
    auto [it, _] = g_displays.try_emplace(display_id);
    it->second.display_id = display_id;
    return it->second;
}

static inline void init_free_driver_slots_once() {
    if (!g_free_drv_ids.empty()) return;
    g_free_drv_ids.reserve(kMaxDriverDisplays);
    for (int i = kMaxDriverDisplays - 1; i >= 0; --i) {
        g_free_drv_ids.push_back(i);
    }
}

bool is_evdi_lindroid(int fd) {
    if (auto* v = drmGetVersion(fd)) {
        bool ok = (v->name_len == strlen("evdi-lindroid") &&
                   strncmp(v->name, "evdi-lindroid", v->name_len) == 0);
        drmFreeVersion(v);
        return ok;
    }
    return false;
}

int find_evdi_lindroid_device() {
    if (DIR* dir = opendir("/dev/dri/")) {
        dirent* entry;

        while ((entry = readdir(dir))) {
            if (strncmp(entry->d_name, "card", 4) != 0)
                continue;

            std::string path = std::string("/dev/dri/") + entry->d_name;
            int fd = open(path.c_str(), O_RDWR | O_CLOEXEC);
            if (fd < 0)
                continue;

            if (is_evdi_lindroid(fd)) {
                std::cout << "Found evdi-lindroid at " << path << std::endl;

                if (drmIsMaster(fd) &&
                    ioctl(fd, DRM_IOCTL_DROP_MASTER, nullptr) < 0) {
                    std::cerr << "Failed to drop master on " << path
                              << ": " << strerror(errno) << std::endl;
                    close(fd);
                    closedir(dir);
                    return -1;
                }
                closedir(dir);
                return fd;
            }
            close(fd);
        }
        closedir(dir);
    }
    return -1;
}

int open_evdi_lindroid_or_create() {
    int fd = find_evdi_lindroid_device();
    if (fd >= 0) {
        return fd;
    }

    //try to create device
    std::cout << "evdi-lindroid not found. Attempting to create..." << std::endl;
    std::ofstream evdi_add("/sys/devices/evdi-lindroid/add");
    if (!evdi_add) {
        std::cerr << "Failed to write to /sys/devices/evdi-lindroid/add: " << strerror(errno) << std::endl;
        return -1;
    }

    evdi_add << "1";
    evdi_add.close();

    int wait_interval = 1; // interval between evdi device check
    int total_wait_limit = 30; // total wait time limit for evdi device check
    for (int wait_time = 0; wait_time < total_wait_limit; wait_time += wait_interval) {
        fd = find_evdi_lindroid_device();
        if (fd >= 0) {
            return fd;
        }
        sleep(wait_interval);
    }

    std::cerr << "evdi-lindroid still not available after add attempt." << std::endl;
    return -1;
}

static inline int evdi_connect(int fd, int device_index,
                               uint32_t width, uint32_t height,
                               uint32_t refresh_rate, uint32_t display_id,
                               int connected) {
    drm_evdi_connect cmd = {
        .connected = connected,
        .dev_index = device_index,
        .width = width,
        .height = height,
        .refresh_rate = refresh_rate,
        .display_id = display_id,
    };

    if (ioctl(fd, DRM_IOCTL_EVDI_CONNECT, &cmd) < 0) {
        perror("DRM_IOCTL_EVDI_CONNECT failed");
        return -1;
    }

    return 0;
}

int update_display(int display_id);

static inline int drv_id_for_hwc(long long hwc_id) {
    return g_hwc_to_drv.count(hwc_id) ? g_hwc_to_drv[hwc_id] : -1;
}

void onVsyncReceived(HWC2EventListener* listener, int32_t sequenceId,
                     hwc2_display_t display, int64_t timestamp)
{
}

static inline int alloc_driver_slot_for_hwc(long long hwc_id) {
    if (int drv = drv_id_for_hwc(hwc_id); drv >= 0) return drv;
    if (g_free_drv_ids.empty()) return -1;

    int drv = g_free_drv_ids.back();
    g_free_drv_ids.pop_back();
    g_hwc_to_drv[hwc_id] = drv;
    g_drv_to_hwc[drv] = hwc_id;
    return drv;
}

static inline void release_driver_slot_for_hwc(long long hwc_id) {
    if (auto it = g_hwc_to_drv.find(hwc_id); it != g_hwc_to_drv.end()) {
        int drv = it->second;
        g_hwc_to_drv.erase(it);
        g_drv_to_hwc.erase(drv);
        g_free_drv_ids.push_back(drv);
    }
}

void onHotplugReceived(HWC2EventListener*,
                       int32_t sequenceId,
                       hwc2_display_t display,
                       bool connected,
                       bool primaryDisplay)
{
    printf("onHotplugReceived(%d, %" PRIu64 ", %s, %s)\n",
           sequenceId, display,
           connected ? "connected" : "disconnected",
           primaryDisplay ? "primary" : "external");

    hwc2_compat_device_on_hotplug(hwcDevice, display, connected);
    init_free_driver_slots_once();

    const long long hwc_id = display;
    int drv_id = drv_id_for_hwc(hwc_id);

    if (connected) {
        if (drv_id < 0 && (drv_id = alloc_driver_slot_for_hwc(hwc_id)) < 0) {
            std::cerr << "No free driver display slots; ignoring HWC id " << hwc_id << "\n";
            return;
        }

        Display& D = get_or_create_display(drv_id);
        D.display_id = drv_id;
        D.hwcDisplay = D.hwcDisplay ?: hwc2_compat_device_get_display_by_id(hwcDevice, display);
        if (!D.hwcDisplay) {
            std::cerr << "HWC display handle not available for id " << hwc_id << "\n";
            return;
        }

        if (drm_ready && drm_fd >= 0)
            update_display(drv_id);
        else
            printf("Deferring CONNECT for driver slot %d (HWC %" PRIu64 ")\n",
                   drv_id, (uint64_t)hwc_id);
    } else if (drv_id >= 0) {
        Display& D = get_or_create_display(drv_id);
        evdi_connect(drm_fd, 0, 0, 0, 0, drv_id, 0);
        if (D.layer && D.hwcDisplay)
            hwc2_compat_display_destroy_layer(D.hwcDisplay, D.layer);
        D = {};
        release_driver_slot_for_hwc(hwc_id);
    }
}

void onRefreshReceived(HWC2EventListener* listener,
                       int32_t sequenceId, hwc2_display_t display)
{
}

HWC2EventListener eventListener = {
    &onVsyncReceived,
    &onHotplugReceived,
    &onRefreshReceived
};

static bool import_buffer(int drm_fd, int display_id, int id, BufferEntry& out)
{
    drm_evdi_get_fd cmd{};
    cmd.display_id = display_id;
    cmd.buffer_id = id;

    if (ioctl(drm_fd, DRM_IOCTL_EVDI_GET_FD, &cmd) < 0 || cmd.num_fds <= 0) {
        fprintf(stderr, "EVDI_GET_FD failed\n");
        return false;
    }

    auto close_fds = [&]() {
        for (int i = 0; i < cmd.num_fds; i++)
            if (cmd.fds[i] >= 0) close(cmd.fds[i]);
    };

    const int meta_fd    = cmd.fds[cmd.num_fds - 1];
    const int num_planes = cmd.num_fds - 1;

    int header[3];
    if (pread(meta_fd, header, sizeof(header), 0) != (ssize_t)sizeof(header)) {
        fprintf(stderr, "Failed to read metadata header\n");
        close_fds();
        return false;
    }

    int num_ints = header[2];
    if (num_ints < 0 || num_ints > 1024) {
        fprintf(stderr, "Invalid num_ints\n");
        close_fds();
        return false;
    }

    std::vector<int> meta_extra(num_ints);
    if (pread(meta_fd, meta_extra.data(),
              num_ints * sizeof(int),
              sizeof(header)) != (ssize_t)(num_ints * sizeof(int))) {
        fprintf(stderr, "Failed to read metadata\n");
        close_fds();
        return false;
    }

    native_handle_t* nh = native_handle_create(num_planes, num_ints);
    if (!nh) {
        fprintf(stderr, "native_handle_create failed\n");
        close_fds();
        return false;
    }

    nh->version = header[0];

    for (int i = 0; i < num_planes; i++)
        nh->data[i] = cmd.fds[i];
    for (int i = 0; i < num_ints; i++)
        nh->data[num_planes + i] = meta_extra[i];

    const native_handle_t* imported = nullptr;
    if (hybris_gralloc_import_buffer(nh, &imported) != 0 || !imported) {
        fprintf(stderr, "Failed to import gralloc buffer\n");
        native_handle_delete(nh);
        close_fds();
        return false;
    }

    native_handle_delete(nh);

    out.handle = const_cast<native_handle_t*>(imported);

    close_fds();
    return true;
}

void handle_disp_pwr(void *data, int /*poll_id*/, int drm_fd)
{
    struct { int display_id; bool power_on; } ex;
    memcpy(&ex, data, sizeof(ex));

    const int display_id = ex.display_id;
    const bool power_on = ex.power_on;

    Display& D = get_or_create_display(display_id);

    hwc2_compat_display_set_power_mode(D.hwcDisplay, power_on ? HWC2_POWER_MODE_ON : HWC2_POWER_MODE_OFF);

    D.powerOn = power_on;

}

void destroy_buff(void *data, int /*poll_id*/, int drm_fd)
{
    struct { int buf_id; } ex;
    memcpy(&ex, data, sizeof(ex));

    auto it = g_buffers.find(ex.buf_id);
    if (it != g_buffers.end())
    {
        auto& entry = it->second;

        if (entry.rwb)
            delete entry.rwb;

        if (entry.handle)
            hybris_gralloc_release(entry.handle, 1);

        g_buffers.erase(it);
    }
}

void swap_to_buff(void *data, int /*poll_id*/, int drm_fd)
{
    struct { int id; int display_id; } ex;
    memcpy(&ex, data, sizeof(ex));

    const int id = ex.id;
    const int display_id = ex.display_id;

    Display& D = get_or_create_display(display_id);

    if(!D.powerOn){
        hwc2_compat_display_set_power_mode(D.hwcDisplay, HWC2_POWER_MODE_ON);
        D.powerOn = true;
    }

    drm_evdi_flipped vs{ .display_id = (uint32_t)display_id };

    auto fail = [&]() {
        ioctl(drm_fd, DRM_IOCTL_EVDI_FLIPPED, &vs);
    };

    if (!D.hwcDisplay || D.width == 0 || D.height == 0) {
        fprintf(stderr, "Display %d not ready\n", display_id);
        fail();
        return;
    }

    auto& entry = g_buffers[id];

    if (!entry.handle) {
        if (!import_buffer(drm_fd, display_id, id, entry)) {
            fail();
            return;
        }
    }

    if (!entry.rwb) {
        entry.rwb = new RemoteWindowBuffer(
            D.width, D.height, D.stride,
            HAL_PIXEL_FORMAT_RGBA_8888,
            kRwbUsage, entry.handle
        );
        entry.rwb->setAllocated(true);
    }

    hwc2_compat_display_set_client_target(
        D.hwcDisplay, 0, entry.rwb, -1, HAL_DATASPACE_UNKNOWN
    );

    uint32_t numTypes = 0, numRequests = 0;
    hwc2_error_t err = hwc2_compat_display_validate(D.hwcDisplay, &numTypes, &numRequests);

    if (err != HWC2_ERROR_NONE && err != HWC2_ERROR_HAS_CHANGES) {
        std::cerr << "validate failed: " << err << "\n";
        fail();
        return;
    }

    if (numTypes || numRequests) {
        if ((err = hwc2_compat_display_accept_changes(D.hwcDisplay)) != HWC2_ERROR_NONE) {
            std::cerr << "acceptChanges failed: " << err << "\n";
            fail();
            return;
        }
    }

    int presentFence = -1;
    if ((err = hwc2_compat_display_present(D.hwcDisplay, &presentFence)) != HWC2_ERROR_NONE) {
        std::cerr << "present failed: " << err << "\n";
        fail();
        return;
    }

    if (presentFence != -1) {
        sync_wait(presentFence, -1);
        close(presentFence);
    }

    ioctl(drm_fd, DRM_IOCTL_EVDI_FLIPPED, &vs);
}

static inline int hz_from_period_ns(int32_t ns) {
    return (ns > 0) ? (int)std::lround(1e9 / (double)ns) : 60;
}

static inline int get_refresh_hz_from_active_config(const HWC2DisplayConfig* cfg)
{
    return hz_from_period_ns(cfg->vsyncPeriod);
}

int update_display(int display_id) {
    Display& D = get_or_create_display(display_id);
    if (!D.hwcDisplay) return -1;
    HWC2DisplayConfig* config = hwc2_compat_display_get_active_config(D.hwcDisplay);
    if (!config) {
        fprintf(stderr, "update_display(%d): no active HWC config yet, will retry on next refresh\n",
                display_id);
        return -1;
    }

    if (!D.hwcDisplay) {
        long long hwc_id = g_drv_to_hwc[display_id];
        D.hwcDisplay = hwc2_compat_device_get_display_by_id(hwcDevice, (hwc2_display_t)hwc_id);
    }

    if (config->width <= 0 || config->height <= 0) {
        fprintf(stderr, "update_display(%d): invalid geometry %dx%d, deferring\n",
                display_id, config->width, config->height);
        return -1;
    }

    if (!drm_ready || drm_fd < 0) {
        fprintf(stderr, "update_display(%d): DRM not ready, deferring CONNECT\n", display_id);
        return -1;
    }

    printf("display %d width: %i height: %i\n", display_id, config->width, config->height);
    if (D.width != config->width || D.height != config->height) {
        D.width = config->width;
        D.height = config->height;

        if (D.layer) {
            hwc2_compat_display_destroy_layer(D.hwcDisplay, D.layer);
            D.layer = nullptr;
        }
        D.layer = hwc2_compat_display_create_layer(D.hwcDisplay);

        hwc2_compat_layer_set_blend_mode(D.layer, HWC2_BLEND_MODE_NONE);
        hwc2_compat_layer_set_composition_type(D.layer, HWC2_COMPOSITION_CLIENT);
        hwc2_compat_layer_set_source_crop(D.layer, 0.0f, 0.0f, config->width, config->height);
        hwc2_compat_layer_set_display_frame(D.layer, 0, 0, config->width, config->height);
        hwc2_compat_layer_set_visible_region(D.layer, 0, 0, config->width, config->height);

        int refresh_hz = get_refresh_hz_from_active_config(config);

        std::ostringstream oss;
        oss << "EDID for " << config->width << "x" << config->height
            << "@" << refresh_hz << "Hz 'Lindroid display " << display_id << "'";
        std::cout << oss.str() << std::endl;

        if (evdi_connect(drm_fd, 0,
                         (uint32_t)config->width, (uint32_t)config->height,
                         (uint32_t)refresh_hz, (uint32_t)display_id, 1) < 0) {
            return EXIT_FAILURE;
        }
    }
    return 0;
}

// Dedicated poll thread
static void poll_thread_main() {
    drm_evdi_poll poll_cmd{};
    uint8_t poll_payload[32]; // match EVDI_EVENT_PAYLOAD_MAX
    poll_cmd.data = poll_payload;

    while (g_running.load(std::memory_order_acquire)) {
        if (ioctl(drm_fd, DRM_IOCTL_EVDI_POLL, &poll_cmd))
            continue;

        switch (poll_cmd.event) {
        case swap_to:
            swap_to_buff(poll_cmd.data, poll_cmd.poll_id, drm_fd);
            break;
        case destroy_buf:
            destroy_buff(poll_cmd.data, poll_cmd.poll_id, drm_fd);
            break;
        case disp_pwr:
            handle_disp_pwr(poll_cmd.data, poll_cmd.poll_id, drm_fd);
            break;    
        default:
            break;
        }
    }
}

static void handle_signal(int signo)
{
    (void)signo;
    g_running.store(false, std::memory_order_release);
}

static void install_signal_handlers()
{
    struct sigaction sa;
    std::memset(&sa, 0, sizeof(sa));
    sa.sa_handler = handle_signal;
    sigemptyset(&sa.sa_mask);
    sigaction(SIGINT, &sa, nullptr);
    sigaction(SIGTERM, &sa, nullptr);
}

int main() {
    int composerSequenceId = 0;

    sd_notifyf(0, "MAINPID=%lu", (unsigned long)getpid());
    sd_notify(0, "STATUS=Initializing create-disp…");

    init_free_driver_slots_once();
    g_buffers.reserve(kExpectedHandles);
    g_displays.reserve(kMaxDriverDisplays);
    g_hwc_to_drv.reserve(kMaxDriverDisplays);
    g_drv_to_hwc.reserve(kMaxDriverDisplays);

    // Open or create DRM fd
    drm_fd = -1;
    for (int i = 0; i < 5000 && drm_fd < 0; ++i) {
        drm_fd = find_evdi_lindroid_device();
        usleep(1000);
    }
    if (drm_fd < 0)
        drm_fd = open_evdi_lindroid_or_create();
    if (drm_fd < 0)
        return EXIT_FAILURE;
    drm_ready = true;

    // Initialize HWC device
    hwcDevice = hwc2_compat_device_new(false);
    if (!hwcDevice) return EXIT_FAILURE;
    hwc2_compat_device_register_callback(hwcDevice, &eventListener, composerSequenceId);

    // Initial display update
    for (auto& [hwc_id, drv_id] : g_hwc_to_drv) {
        Display& D = g_displays[drv_id];
        if (!D.hwcDisplay) {
            D.hwcDisplay = hwc2_compat_device_get_display_by_id(hwcDevice, (hwc2_display_t)hwc_id);
        }
        if (D.hwcDisplay) update_display(drv_id);
    }

    install_signal_handlers();

    sd_notify(0, "READY=1");
    sd_notify(0, "STATUS=create-disp ready.");

    // Start threads
    try { g_poll_thread = std::thread(poll_thread_main); }
    catch (...)
    {
        fprintf(stderr, "Failed to create poll thread\n");
        close(drm_fd); return EXIT_FAILURE;
    }

    // Main loop
    while (g_running.load(std::memory_order_acquire)) pause();

    // Shutdown
    sd_notify(0, "STATUS=Stopping poll thread…");
    if (g_poll_thread.joinable()) g_poll_thread.join();

    close(drm_fd);
    sd_notify(0, "STATUS=Shutting down…");
    return EXIT_SUCCESS;
}