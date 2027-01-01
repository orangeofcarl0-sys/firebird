#include <errno.h>
#include <fcntl.h>
#include <netinet/in.h>
#include <sys/socket.h>
#include <unistd.h>

#include <chrono>
#include <cstdarg>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>
#include <vector>

#include "core/cpu.h"
#include "core/debug.h"
#include "core/des.h"
#include "core/emu.h"
#include "core/fidelity.h"
#include "core/flash.h"
#include "core/interrupt.h"
#include "core/keypad.h"
#include "core/lcd.h"
#include "core/mem.h"
#include "core/misc.h"
#include "core/mmu.h"
#include "core/translate.h"
#include "core/cpu_pipe.h"
#include "core/usb.h"
#include "core/usbhost.h"
#include "core/usbip.h"
#include "core/usblink_queue.h"

/* Headless control channel (--control-port).  Commands are line based and
 * processed from gui_do_stuff(), i.e. on the emulator thread:
 *   key <row> <col> <0|1>   press/release a keypad matrix key
 *   tap <row> <col> [ms]    press, then release after ms (default 120)
 *   screen <path.ppm>       dump the current LCD as a PPM image
 *   status                  reply with the current PC
 *   ping                    reply with "pong"
 * This replaces the GUI keypad for automated boot tests. */
static int control_port = 0;
static int control_listen = -1;
static int control_client = -1;
static std::string control_buf;

struct pending_key {
    int row, col;
    std::chrono::steady_clock::time_point release;
};
static std::vector<pending_key> pending_keys;

/* Deterministic virtual-tick key/perf instrumentation for local timing
 * experiments: control_poll() runs once per 10ms virtual throttle tick. */
struct vtap_key {
    int row, col;
    unsigned long long due_tick;
};
static std::vector<vtap_key> vtap_keys;
static unsigned long long control_tick = 0;
static bool run_pending = false;
static unsigned long long run_target_tick = 0;
static bool perf_tick_pending = false;
static unsigned long long perf_tick_due = 0;
static bool tapwait_active = false;
static unsigned long long tapwait_min_tick = 0;
static unsigned long long tapwait_start_tick = 0;
static unsigned long long tapwait_idle_pc = 0;
static int tapwait_idle_count = 0;
static bool synctick_active = false;
static unsigned long long synctick_mod = 100;
static bool synctap_pending = false;
static unsigned long long synctap_mod = 0;
static int synctap_row = 0, synctap_col = 0, synctap_hold = 0;
static int synctap_min_ticks = 0;
static unsigned synctap_idle_pc = 0;

static void control_begin_tapwait(int row, int col, int hold,
                                  int min_ticks, unsigned idle_pc)
{
    perf_insn_count = 0;
    perf_extra_cycles = 0;
    perf_uncached_reads = 0;
    ::keypad_set_key(row, col, true);
    vtap_keys.push_back({row, col, control_tick + (unsigned)hold});
    tapwait_active = true;
    tapwait_min_tick = control_tick + (unsigned)min_ticks;
    tapwait_start_tick = control_tick;
    tapwait_idle_pc = idle_pc;
    tapwait_idle_count = 0;
}

static std::vector<uint8_t> boot2_image;
static uint32_t boot2_base = 0x11800000;
static bool patch_wipe = false;
static std::vector<uint8_t> os_image;
static uint32_t os_base = 0x10000000;
extern int misc_ignore_apd_reset;

static void apply_wipe_patch()
{
    uint8_t *p = (uint8_t *)phys_mem_ptr(0x118011CC, 4);
    if (!p)
        return;
    p[0] = 0x4E;
    p[1] = 0x00;
    p[2] = 0x00;
    p[3] = 0xEA;
    flush_translations();
}

static void control_reply(const char *fmt, ...)
{
    if (control_client < 0)
        return;
    char buf[16384];
    va_list ap;
    va_start(ap, fmt);
    int n = vsnprintf(buf, sizeof(buf), fmt, ap);
    va_end(ap);
    if (n > 0)
        (void)send(control_client, buf, (size_t)n, MSG_NOSIGNAL);
}

static void dump_screen_ppm(const char *path)
{
    static uint16_t fb[320 * 240];
    lcd_cx_draw_frame(fb);

    FILE *f = fopen(path, "wb");
    if (!f) {
        control_reply("ERR screen %s\n", strerror(errno));
        return;
    }
    fprintf(f, "P6\n320 240\n255\n");
    for (int i = 0; i < 320 * 240; i++) {
        uint16_t v = fb[i];
        uint8_t rgb[3];
        if (!emulate_cx) {
            /* Classic: 4bpp value in the low nibble, displayed inverted. */
            uint8_t g = (uint8_t)((~v & 0xF) * 17);
            rgb[0] = rgb[1] = rgb[2] = g;
        } else {
            rgb[0] = (uint8_t)(((v >> 11) & 0x1F) * 255 / 31);
            rgb[1] = (uint8_t)(((v >> 5) & 0x3F) * 255 / 63);
            rgb[2] = (uint8_t)((v & 0x1F) * 255 / 31);
        }
        fwrite(rgb, 3, 1, f);
    }
    fclose(f);
    control_reply("OK screen\n");
}

static uint64_t fnv1a64_update(uint64_t h, const void *data, size_t len)
{
    const uint8_t *p = (const uint8_t *)data;
    for (size_t i = 0; i < len; i++) {
        h ^= p[i];
        h *= 1099511628211ULL;
    }
    return h;
}

static uint64_t screen_fnv64(void)
{
    static uint16_t fb[320 * 240];
    lcd_cx_draw_frame(fb);
    return fnv1a64_update(1469598103934665603ULL, fb, sizeof(fb));
}

static void json_escape(const char *src, std::string &out)
{
    out.clear();
    for (const unsigned char *p = (const unsigned char *)src; *p; p++) {
        switch (*p) {
        case '"': out += "\\\""; break;
        case '\\': out += "\\\\"; break;
        case '\n': out += "\\n"; break;
        case '\r': out += "\\r"; break;
        case '\t': out += "\\t"; break;
        default:
            if (*p < 0x20) {
                char tmp[8];
                snprintf(tmp, sizeof(tmp), "\\u%04x", *p);
                out += tmp;
            } else {
                out += (char)*p;
            }
        }
    }
}

static void control_handle_line(const std::string &line)
{
    int row, col, ms;
    char path[512];

    if (line.rfind("key ", 0) == 0) {
        if (sscanf(line.c_str(), "key %d %d %d", &row, &col, &ms) == 3) {
            if (row >= 0 && row < 8 && col >= 0 && col < 11) {
                ::keypad_set_key(row, col, ms != 0);
            } else {
                control_reply("ERR range\n");
            }
        } else {
            control_reply("ERR args\n");
        }
    } else if (line.rfind("tap ", 0) == 0) {
        int n = sscanf(line.c_str(), "tap %d %d %d", &row, &col, &ms);
        if (n >= 2) {
            if (n == 2)
                ms = 120;
            if (row >= 0 && row < 8 && col >= 0 && col < 11) {
                /* Local perf instrumentation: reset counters at the exact
                 * moment the key event is delivered so idle time between the
                 * host's perfreset and tap commands is not included. */
                perf_insn_count = 0;
                perf_extra_cycles = 0;
                perf_uncached_reads = 0;
                ::keypad_set_key(row, col, true);
                pending_keys.push_back({row, col,
                    std::chrono::steady_clock::now() + std::chrono::milliseconds(ms)});
            } else {
                control_reply("ERR range\n");
            }
        } else {
            control_reply("ERR args\n");
        }
    } else if (line.rfind("touchpad ", 0) == 0) {
        float x, y;
        int contact, down;
        if (sscanf(line.c_str(), "touchpad %f %f %d %d",
                   &x, &y, &contact, &down) == 4) {
            ::touchpad_set_state(x, y, contact != 0, down != 0);
            control_reply("OK touchpad\n");
        } else {
            control_reply("ERR args\n");
        }
    } else if (line.rfind("saveflash ", 0) == 0) {
        char fp[512];
        if (sscanf(line.c_str(), "saveflash %511s", fp) == 1) {
            control_reply("%s saveflash\n",
                          flash_save_as(fp) == 0 ? "OK" : "ERR");
        } else {
            control_reply("ERR args\n");
        }
    } else if (line.rfind("screen ", 0) == 0) {
        if (sscanf(line.c_str(), "screen %511s", path) == 1)
            dump_screen_ppm(path);
        else
            control_reply("ERR args\n");
    } else if (line == "screen-hash") {
        control_reply("SCREENHASH fnv64=%016llx\n",
                      (unsigned long long)screen_fnv64());
    } else if (line.rfind("fbraw ", 0) == 0) {
        uint32_t control, upbase, lpbase, fb, int_mask;
        lcd_debug_info(&control, &upbase, &lpbase, &fb, &int_mask);
        char path2[512];
        if (sscanf(line.c_str(), "fbraw %511s", path2) == 1 && fb) {
            void *src = phys_mem_ptr(fb, 320 * 240 / 2);
            FILE *f = src ? fopen(path2, "wb") : nullptr;
            if (f) {
                fwrite(src, 320 * 240 / 2, 1, f);
                fclose(f);
                control_reply("OK fbraw\n");
            } else {
                control_reply("ERR fbraw\n");
            }
        } else {
            control_reply("ERR args\n");
        }
    } else if (line == "lcdinfo") {
        uint32_t control, upbase, lpbase, fb, int_mask;
        lcd_debug_info(&control, &upbase, &lpbase, &fb, &int_mask);
        control_reply("LCD control=%08x upbase=%08x lpbase=%08x fb=%08x im=%x mode=%u\n",
                      control, upbase, lpbase, fb, int_mask,
                      (control >> 1) & 7);
    } else if (line == "lcdtiming") {
        uint32_t t[4];
        lcd_debug_timing(t);
        control_reply("LCDTIMING t0=%08x t1=%08x t2=%08x t3=%08x\n",
                      t[0], t[1], t[2], t[3]);
    } else if (line == "usbenum") {
        bool ok = usbhost_start_enum();
        control_reply("%s usbenum state=%s setup=%08x\n",
                      ok ? "OK" : "ERR", usbhost_state_name(),
                      usbhost_last_setup());
    } else if (line == "usbregs") {
        control_reply("USBREG epsr=%x epc=%x addr=%x otgsc=%08x portsc=%08x sts=%08x intr=%08x\n",
                      usb.epsr, usb.epcomplete, usb.deviceaddr,
                      usb.otgsc, usb.portsc, usb.usbsts, usb.usbintr);
    } else if (line == "usbstate") {
        uint32_t dl, cl;
        usbhost_dev_desc(&dl);
        usbhost_cfg_desc(&cl);
        control_reply("USB state=%s dev=%u cfg=%u setup=%08x\n",
                      usbhost_state_name(), dl, cl, usbhost_last_setup());
    } else if (line == "usbdesc") {
        uint32_t dl, cl, i;
        const uint8_t *d = usbhost_dev_desc(&dl);
        const uint8_t *c = usbhost_cfg_desc(&cl);
        char out[1100];
        int n = 0;
        n += snprintf(out + n, sizeof(out) - n, "DEV");
        for (i = 0; i < dl && n < (int)sizeof(out) - 4; i++)
            n += snprintf(out + n, sizeof(out) - n, " %02x", d[i]);
        n += snprintf(out + n, sizeof(out) - n, " CFG");
        for (i = 0; i < cl && n < (int)sizeof(out) - 4; i++)
            n += snprintf(out + n, sizeof(out) - n, " %02x", c[i]);
        control_reply("%s\n", out);
    } else if (line.rfind("usbsend ", 0) == 0) {
        const char *hex = line.c_str() + 8;
        uint8_t data[2048];
        uint32_t n = 0;
        while (hex[0] && hex[1] && n < sizeof(data)) {
            unsigned v;
            if (sscanf(hex, "%2x", &v) != 1)
                break;
            data[n++] = (uint8_t)v;
            hex += 2;
        }
        bool ok = n > 0 && usbhost_bulk_out(data, n);
        control_reply("%s usbsend %u\n", ok ? "OK" : "ERR", n);
    } else if (line.rfind("usbctl ", 0) == 0) {
        uint8_t setup[8];
        const char *hex = line.c_str() + 7;
        bool ok = strlen(hex) >= 16;
        for (int i = 0; ok && i < 8; i++) {
            unsigned v;
            if (sscanf(hex + i * 2, "%2x", &v) != 1)
                ok = false;
            else
                setup[i] = (uint8_t)v;
        }
        if (ok)
            usbhost_control_setup(setup);
        control_reply("%s usbctl\n", ok ? "OK" : "ERR");
    } else if (line.rfind("usbep0out ", 0) == 0) {
        const char *hex = line.c_str() + 10;
        uint8_t data[2048];
        uint32_t n = 0;
        while (hex[0] && hex[1] && n < sizeof(data)) {
            unsigned v;
            if (sscanf(hex, "%2x", &v) != 1)
                break;
            data[n++] = (uint8_t)v;
            hex += 2;
        }
        bool ok = usbhost_ep0_send_out(data, n);
        control_reply("%s usbep0out %u\n", ok ? "OK" : "ERR", n);
    } else if (line == "usbep0read") {
        uint8_t data[2048];
        uint32_t n;
        if (!usbhost_ep0_read(data, &n)) {
            control_reply("NONE\n");
        } else {
            char out[8192];
            int p = snprintf(out, sizeof(out), "EP0 %u ", n);
            for (uint32_t i = 0; i < n && p < (int)sizeof(out) - 4; i++)
                p += snprintf(out + p, sizeof(out) - p, "%02x", data[i]);
            control_reply("%s\n", out);
        }
    } else if (line == "usbzlp") {
        bool ok = usbhost_bulk_out(nullptr, 0);
        control_reply("%s usbzlp\n", ok ? "OK" : "ERR");
    } else if (line == "usbdetach") {
        usb_host_detach();
        usbhost_reset();
        control_reply("OK usbdetach\n");
    } else if (line == "usbattach") {
        usb_host_attach();
        control_reply("OK usbattach\n");
    } else if (line == "usbipstate") {
        char st[256];
        usbip_status(st, sizeof(st));
        control_reply("USBIP %s\n", st);
    } else if (line.rfind("trace", 0) == 0 &&
               (line == "trace" || line == "traceoff" ||
                line.rfind("trace ", 0) == 0)) {
        std::string path;
        if (line.rfind("trace ", 0) == 0)
            path = line.substr(6);
        fidelity_open_trace(path.c_str());
        control_reply("OK trace %s\n", path.empty() ? "off" : path.c_str());
    } else if (line == "translate" || line.rfind("translate ", 0) == 0) {
        if (line == "translate") {
            control_reply("TRANSLATE %s\n", do_translate ? "on" : "off");
        } else {
            int v = -1;
            if (sscanf(line.c_str(), "translate %d", &v) == 1 &&
                (v == 0 || v == 1)) {
                do_translate = (v != 0);
                /* R5 path-regression support: toggle between x86_64 JIT and
                 * the ARM/Thumb interpreter fallback without changing CPU or
                 * memory state; invalidate cached translations so existing
                 * blocks do not bypass the switch. */
                flush_translations();
                addr_cache_flush();
                cpu_pipe_reset_state();
                control_reply("OK translate %d\n", v);
            } else {
                control_reply("ERR args\n");
            }
        }
    } else if (line == "fidelity" || line == "fidelityreload") {
        if (line == "fidelityreload") {
            fidelity_reload();
            /* R4: translated x86_64 blocks bake pipeline/hazard constants
             * (branch/load-use penalties); invalidate them so hot-reloaded
             * fidelity config applies to already-translated guest code too. */
            flush_translations();
            addr_cache_flush();
            cpu_pipe_reset_state();
        }
        char buf[4096];
        fidelity_snapshot(buf, sizeof(buf));
        control_reply("FIDELITY %s\n", buf);
    } else if (line == "savesnap" || line.rfind("savesnap ", 0) == 0) {
        std::string path = (line.size() > 9) ? line.substr(9) : std::string();
        size_t first = path.find_first_not_of(" \t");
        path = (first == std::string::npos) ? std::string() : path.substr(first);
        while (!path.empty() && (path.back() == ' ' || path.back() == '\t'))
            path.pop_back();
        if (path.empty()) {
            control_reply("ERR args\n");
        } else {
            bool ok = emu_suspend(path.c_str());
            control_reply("OK savesnap %d\n", ok ? 1 : 0);
        }
    } else if (line == "loadsnap" || line.rfind("loadsnap ", 0) == 0) {
        std::string path = (line.size() > 9) ? line.substr(9) : std::string();
        size_t first = path.find_first_not_of(" \t");
        path = (first == std::string::npos) ? std::string() : path.substr(first);
        while (!path.empty() && (path.back() == ' ' || path.back() == '\t'))
            path.pop_back();
        if (path.empty()) {
            control_reply("ERR args\n");
        } else {
            bool ok = emu_load_snapshot(path.c_str());
            control_reply("OK loadsnap %d\n", ok ? 1 : 0);
        }
    } else if (line == "pmuinfo") {
        control_reply("PMU clocks_load=%08x clocks=%08x wake=%08x disable=%08x disable2=%08x on_irq=%d suspect=%u last_suspect=%08x\n",
                      pmu.clocks_load, pmu.clocks, pmu.wake_mask,
                      pmu.disable, pmu.disable2,
                      pmu.on_irq_enabled ? 1 : 0,
                      pmu.clocks_suspect_count, pmu.clocks_last_suspect);
    } else if (line == "deskeylog") {
        uint32_t offs[64], vals[64];
        unsigned n;
        des_key_log(offs, vals, &n);
        char out[2048];
        int p = snprintf(out, sizeof(out), "DESLOG %u", n);
        for (unsigned i = 0; i < n && p < (int)sizeof(out) - 16; i++)
            p += snprintf(out + p, sizeof(out) - p, " %x:%08x", offs[i], vals[i]);
        control_reply("%s\n", out);
    } else if (line.rfind("rdwatch ", 0) == 0) {
        unsigned lo, hi;
        if (sscanf(line.c_str(), "rdwatch start %x %x", &lo, &hi) == 2) {
            rdwatch_start(lo, hi);
            control_reply("OK rdwatch start %08x %08x\n", lo, hi);
        } else if (line == "rdwatch stop") {
            rdwatch_stop();
            control_reply("OK rdwatch stop\n");
        } else if (line == "rdwatch dump") {
            static uint32_t pages[16384];
            int n = rdwatch_list(pages, 16384);
            static char out[16000];
            int p = snprintf(out, sizeof(out), "RDWATCH %d", n);
            for (int i = 0; i < n && p < (int)sizeof(out) - 16; i++)
                p += snprintf(out + p, sizeof(out) - p, " %x", pages[i]);
            control_reply("%s\n", out);
        } else {
            control_reply("ERR rdwatch\n");
        }
    } else if (line.rfind("mem ", 0) == 0) {
        unsigned addr, len;
        if (sscanf(line.c_str(), "mem %x %u", &addr, &len) == 2 && len <= 256) {
            uint8_t *p = (uint8_t *)phys_mem_ptr(addr, len);
            if (!p) {
                control_reply("ERR mem\n");
            } else {
                char out[1200];
                int n = snprintf(out, sizeof(out), "MEM %08x", addr);
                for (unsigned i = 0; i < len && n < (int)sizeof(out) - 4; i++)
                    n += snprintf(out + n, sizeof(out) - n, " %02x", p[i]);
                control_reply("%s\n", out);
            }
        } else {
            control_reply("ERR args\n");
        }
    } else if (line == "usbrecv") {
        uint8_t data[2048];
        uint32_t n;
        if (!usbhost_bulk_in(data, &n)) {
            control_reply("NONE\n");
        } else {
        char out[8192];
        int p = snprintf(out, sizeof(out), "RX %u ", n);
            for (uint32_t i = 0; i < n && p < (int)sizeof(out) - 4; i++)
                p += snprintf(out + p, sizeof(out) - p, "%02x", data[i]);
            control_reply("%s\n", out);
        }
    } else if (line == "usbrxcount") {
        control_reply("RXCOUNT %u\n", usbhost_rx_count());
    } else if (line == "noapd") {
        misc_ignore_apd_reset = 1;
        control_reply("OK noapd\n");
    } else if (line == "apd") {
        misc_ignore_apd_reset = 0;
        control_reply("OK apd\n");
    } else if (line == "status") {
        control_reply("PC=%08x CPSR=%08x\n", arm.reg[15], get_cpsr());
    } else if (line == "regs") {
        control_reply(
            "REGS r0=%08x r1=%08x r2=%08x r3=%08x r4=%08x r5=%08x r6=%08x r7=%08x "
            "r8=%08x r9=%08x r10=%08x r11=%08x r12=%08x r13=%08x r14=%08x r15=%08x "
            "cpsr=%08x spsr=%08x mode=%02x thumb=%d\n",
            arm.reg[0], arm.reg[1], arm.reg[2], arm.reg[3],
            arm.reg[4], arm.reg[5], arm.reg[6], arm.reg[7],
            arm.reg[8], arm.reg[9], arm.reg[10], arm.reg[11],
            arm.reg[12], arm.reg[13], arm.reg[14], arm.reg[15],
            get_cpsr(), get_spsr(), arm.cpsr_low28 & 0x1F,
            (arm.cpsr_low28 & 0x20) ? 1 : 0);
    } else if (line == "statehash") {
        uint64_t h = 1469598103934665603ULL;
        h = fnv1a64_update(h, &arm, sizeof(arm));
        if (mem_areas[1].ptr && mem_areas[1].size)
            h = fnv1a64_update(h, mem_areas[1].ptr, mem_areas[1].size);
        control_reply("STATEHASH fnv64=%016llx\n", (unsigned long long)h);
    } else if (line == "stats" || line == "stats --json") {
        uint32_t lcd_control = 0, lcd_upbase = 0, lcd_lpbase = 0, lcd_fb = 0, lcd_im = 0;
        lcd_debug_info(&lcd_control, &lcd_upbase, &lcd_lpbase, &lcd_fb, &lcd_im);
        uint64_t sh = screen_fnv64();
        if (line == "stats --json") {
            char fbuf[8192];
            fidelity_snapshot(fbuf, sizeof(fbuf));
            std::string fesc;
            json_escape(fbuf, fesc);
            char out[12288];
            snprintf(out, sizeof(out),
                "{\"pc\":\"%08x\",\"cpsr\":\"%08x\",\"mode\":%u,\"thumb\":%d,"
                "\"insns\":%llu,\"extra_cycles\":%llu,\"uncached_reads\":%llu,"
                "\"ticks\":%llu,\"screen_fnv64\":\"%016llx\","
                "\"lcd\":{\"control\":\"%08x\",\"upbase\":\"%08x\",\"lpbase\":\"%08x\",\"fb\":\"%08x\",\"int_mask\":%u},"
                "\"pmu\":{\"clocks_load\":\"%08x\",\"clocks\":\"%08x\",\"wake\":\"%08x\",\"disable\":\"%08x\",\"disable2\":\"%08x\",\"on_irq\":%d,\"suspect\":%u},"
                "\"fidelity\":\"%s\"}\n",
                arm.reg[15], get_cpsr(), arm.cpsr_low28 & 0x1F,
                (arm.cpsr_low28 & 0x20) ? 1 : 0,
                perf_insn_count, perf_extra_cycles, perf_uncached_reads,
                control_tick, (unsigned long long)sh,
                lcd_control, lcd_upbase, lcd_lpbase, lcd_fb, lcd_im,
                pmu.clocks_load, pmu.clocks, pmu.wake_mask, pmu.disable, pmu.disable2,
                pmu.on_irq_enabled ? 1 : 0, pmu.clocks_suspect_count,
                fesc.c_str());
            control_reply("STATS %s", out);
        } else {
            control_reply(
                "STATS pc=%08x cpsr=%08x insns=%llu extra=%llu uncached=%llu "
                "ticks=%llu screen=%016llx lcd=%08x/%08x/%08x pmu=%08x/%08x\n",
                arm.reg[15], get_cpsr(), perf_insn_count, perf_extra_cycles,
                perf_uncached_reads, control_tick, (unsigned long long)sh,
                lcd_control, lcd_upbase, lcd_fb, pmu.clocks_load, pmu.clocks);
        }
    } else if (line == "perf") {
        control_reply("PERF insns=%llu extra=%llu uncached=%llu\n",
                      perf_insn_count, perf_extra_cycles, perf_uncached_reads);
    } else if (line == "perfreset") {
        perf_insn_count = 0;
        perf_extra_cycles = 0;
        perf_uncached_reads = 0;
        control_reply("OK perfreset\n");
    } else if (line == "cxtimer") {
        timer_cx_reset();
        timer_cx_compat = 1;
        control_reply("OK cxtimer\n");
    } else if (line == "forcecx") {
        misc_force_cx_board = 1;
        int_cx_compat = 1;
        memory_force_cx();
        control_reply("OK forcecx\n");
    } else if (line.rfind("iowr ", 0) == 0) {
        unsigned addr, value;
        if (sscanf(line.c_str(), "iowr %x %x", &addr, &value) == 2) {
            mmio_write_word(addr, value);
            control_reply("OK iowr %08x=%08x\n", addr, value);
        } else {
            control_reply("ERR args\n");
        }
    } else if (line.rfind("peek ", 0) == 0) {
        unsigned addr;
        if (sscanf(line.c_str(), "peek %x", &addr) == 1)
            control_reply("PEEK %08x=%08x\n", addr, mmio_read_word(addr));
        else
            control_reply("ERR args\n");
    } else if (line.rfind("loadblob ", 0) == 0) {
        /* loadblob <addr> <path>: copy a host file into guest physical RAM. */
        unsigned addr;
        int pos = 0;
        if (sscanf(line.c_str(), "loadblob %x %n", &addr, &pos) == 1 && pos > 0) {
            const char *path = line.c_str() + pos;
            FILE *f = fopen(path, "rb");
            if (!f) {
                control_reply("ERR open\n");
            } else {
                fseek(f, 0, SEEK_END);
                long size = ftell(f);
                fseek(f, 0, SEEK_SET);
                if (size <= 0 || size > 0x4000000) {
                    fclose(f);
                    control_reply("ERR size %ld\n", size);
                } else {
                    uint8_t *p = (uint8_t *)phys_mem_ptr(addr, (uint32_t)size);
                    if (!p) {
                        fclose(f);
                        control_reply("ERR mem\n");
                    } else {
                        size_t got = fread(p, 1, (size_t)size, f);
                        fclose(f);
                        flush_translations();
                        addr_cache_flush();
                        control_reply("OK loadblob %u %s\n", (unsigned)got, path);
                    }
                }
            }
        } else {
            control_reply("ERR args\n");
        }
    } else if (line.rfind("poke ", 0) == 0) {
        /* poke <addr> <hex>: write bytes to physical memory (research shim). */
        unsigned addr;
        int pos = 0;
        if (sscanf(line.c_str(), "poke %x %n", &addr, &pos) == 1 && pos > 0) {
            const char *hex = line.c_str() + pos;
            uint32_t n = (uint32_t)strlen(hex) / 2;
            uint8_t *p = (uint8_t *)phys_mem_ptr(addr, n ? n : 1);
            if (!p) {
                control_reply("ERR poke\n");
            } else {
                uint32_t done = 0;
                for (uint32_t i = 0; i < n; i++) {
                    unsigned v;
                    if (sscanf(hex + i * 2, "%2x", &v) != 1)
                        break;
                    p[i] = (uint8_t)v;
                    done++;
                }
                flush_translations();
                addr_cache_flush();
                control_reply("OK poke %u\n", done);
            }
        } else {
            control_reply("ERR args\n");
        }
    } else if (line.rfind("adcset ", 0) == 0) {
        int ch, raw;
        if (sscanf(line.c_str(), "adcset %d %d", &ch, &raw) == 2 &&
            ch >= 0 && ch < 7 && raw >= 0 && raw <= 0x3FF) {
            adc_set_override(ch, raw);
            control_reply("OK adcset %d %d\n", ch, raw);
        } else {
            control_reply("ERR args\n");
        }
    } else if (line == "adcreset") {
        adc_clear_overrides();
        control_reply("OK adcreset\n");
    } else if (line.rfind("gpioset ", 0) == 0) {
        int port, bit, value;
        if (sscanf(line.c_str(), "gpioset %d %d %d", &port, &bit, &value) == 3 &&
            port >= 0 && port < 8 && bit >= 0 && bit < 8 && (value == 0 || value == 1)) {
            gpio_set_input_bit(port, bit, value);
            control_reply("OK gpioset %d %d %d\n", port, bit, value);
        } else {
            control_reply("ERR args\n");
        }
    } else if (line == "gpioinfo") {
        control_reply("GPIO in=%02x%02x%02x%02x%02x%02x%02x%02x out=%02x%02x%02x%02x%02x%02x%02x%02x dir=%02x%02x%02x%02x%02x%02x%02x%02x irq=%02x%02x%02x%02x%02x%02x%02x%02x en=%02x%02x%02x%02x%02x%02x%02x%02x\n",
                      gpio.input.b[0], gpio.input.b[1], gpio.input.b[2], gpio.input.b[3],
                      gpio.input.b[4], gpio.input.b[5], gpio.input.b[6], gpio.input.b[7],
                      gpio.output.b[0], gpio.output.b[1], gpio.output.b[2], gpio.output.b[3],
                      gpio.output.b[4], gpio.output.b[5], gpio.output.b[6], gpio.output.b[7],
                      gpio.direction.b[0], gpio.direction.b[1], gpio.direction.b[2], gpio.direction.b[3],
                      gpio.direction.b[4], gpio.direction.b[5], gpio.direction.b[6], gpio.direction.b[7],
                      gpio.irq_status.b[0], gpio.irq_status.b[1], gpio.irq_status.b[2], gpio.irq_status.b[3],
                      gpio.irq_status.b[4], gpio.irq_status.b[5], gpio.irq_status.b[6], gpio.irq_status.b[7],
                      gpio.irq_enable.b[0], gpio.irq_enable.b[1], gpio.irq_enable.b[2], gpio.irq_enable.b[3],
                      gpio.irq_enable.b[4], gpio.irq_enable.b[5], gpio.irq_enable.b[6], gpio.irq_enable.b[7]);
    } else if (line == "kpadinfo") {
        control_reply("KPC ctl=%x size=%x ien=%x iact=%x row=%u km0=%04x km1=%04x\n",
                      keypad.kpc.control, keypad.kpc.size,
                      keypad.kpc.int_enable, keypad.kpc.int_active,
                      keypad.kpc.current_row, keypad.key_map[0], keypad.key_map[1]);
    } else if (line == "patchwipe") {
        patch_wipe = true;
        apply_wipe_patch();
        control_reply("OK patchwipe\n");
    } else if (line == "injectos") {
        if (os_image.empty()) {
            control_reply("ERR no os image\n");
        } else {
            uint8_t *target = (uint8_t *)phys_mem_ptr(os_base, (uint32_t)os_image.size());
            if (!target) {
                control_reply("ERR os too big\n");
            } else {
                memcpy(target, os_image.data(), os_image.size());
                flush_translations();
                addr_cache_flush();
                arm.reg[13] = 0xA4009EC8;
                arm.reg[14] = 0;
                set_cpsr_full(0x060000D3);
                arm.reg[15] = os_base;
                cpu_events &= ~EVENT_WAITING;
                control_reply("OK injectos PC=%08x\n", arm.reg[15]);
            }
        }
    } else if (line.rfind("run ", 0) == 0) {
        unsigned long long ticks = 0;
        if (sscanf(line.c_str(), "run %llu", &ticks) == 1) {
            if (ticks == 0) {
                control_reply("OK run ticks=%llu\n", control_tick);
            } else if (run_pending) {
                control_reply("ERR busy\n");
            } else {
                run_pending = true;
                run_target_tick = control_tick + ticks;
            }
        } else {
            control_reply("ERR args\n");
        }
    } else if (line.rfind("synctick ", 0) == 0) {
        unsigned long long mod = 0;
        if (sscanf(line.c_str(), "synctick %llu", &mod) == 1 && mod > 0) {
            synctick_active = true;
            synctick_mod = mod;
            if (control_tick % mod == 0) {
                synctick_active = false;
                control_reply("TICK=%llu\n", control_tick);
            }
        } else {
            control_reply("ERR args\n");
        }
    } else if (line.rfind("tapwait ", 0) == 0) {
        int row, col, hold, min_ticks;
        unsigned idle_pc = 0;
        if (sscanf(line.c_str(), "tapwait %d %d %d %d %x",
                   &row, &col, &hold, &min_ticks, &idle_pc) == 5 &&
            row >= 0 && row < 8 && col >= 0 && col < 11 &&
            hold > 0 && min_ticks >= 0) {
            control_begin_tapwait(row, col, hold, min_ticks, idle_pc);
        } else {
            control_reply("ERR args\n");
        }
    } else if (line.rfind("synctap ", 0) == 0) {
        unsigned long long mod = 0;
        int row, col, hold, min_ticks;
        unsigned idle_pc = 0;
        if (sscanf(line.c_str(), "synctap %llu %d %d %d %d %x",
                   &mod, &row, &col, &hold, &min_ticks, &idle_pc) == 6 &&
            mod > 0 && row >= 0 && row < 8 && col >= 0 && col < 11 &&
            hold > 0 && min_ticks >= 0) {
            if (tapwait_active || synctap_pending) {
                control_reply("ERR busy\n");
            } else {
                synctap_pending = true;
                synctap_mod = mod;
                synctap_row = row;
                synctap_col = col;
                synctap_hold = hold;
                synctap_min_ticks = min_ticks;
                synctap_idle_pc = idle_pc;
            }
        } else {
            control_reply("ERR args\n");
        }
    } else if (line.rfind("tapv ", 0) == 0) {
        int row, col, hold;
        if (sscanf(line.c_str(), "tapv %d %d %d", &row, &col, &hold) == 3 &&
            row >= 0 && row < 8 && col >= 0 && col < 11 && hold > 0) {
            perf_insn_count = 0;
            perf_extra_cycles = 0;
            perf_uncached_reads = 0;
            ::keypad_set_key(row, col, true);
            vtap_keys.push_back({row, col, control_tick + (unsigned)hold});
            control_reply("OK tapv\n");
        } else {
            control_reply("ERR args\n");
        }
    } else if (line == "statperf") {
        control_reply("STAT PC=%08x insns=%llu extra=%llu uncached=%llu ticks=%llu\n",
                      arm.reg[15], perf_insn_count, perf_extra_cycles,
                      perf_uncached_reads, control_tick);
    } else if (line.rfind("taptick ", 0) == 0) {
        int row, col, hold, measure;
        if (sscanf(line.c_str(), "taptick %d %d %d %d",
                   &row, &col, &hold, &measure) == 4 &&
            row >= 0 && row < 8 && col >= 0 && col < 11 &&
            hold > 0 && measure > 0) {
            perf_insn_count = 0;
            perf_extra_cycles = 0;
            perf_uncached_reads = 0;
            ::keypad_set_key(row, col, true);
            vtap_keys.push_back({row, col, control_tick + (unsigned)hold});
            perf_tick_pending = true;
            perf_tick_due = control_tick + (unsigned)measure;
        } else {
            control_reply("ERR args\n");
        }
    } else if (line.rfind("perftick ", 0) == 0) {
        int n;
        if (sscanf(line.c_str(), "perftick %d", &n) == 1 && n > 0) {
            perf_insn_count = 0;
            perf_extra_cycles = 0;
            perf_uncached_reads = 0;
            perf_tick_pending = true;
            perf_tick_due = control_tick + (unsigned)n;
        } else {
            control_reply("ERR args\n");
        }
    } else if (line == "profreset") {
        memset(perf_profile_hist, 0, sizeof(perf_profile_hist));
        memset(perf_profile_hi, 0, sizeof(perf_profile_hi));
        perf_profile_countdown = 256;
        control_reply("OK profreset\n");
    } else if (line.rfind("profdumphi ", 0) == 0) {
        char fp[512];
        if (sscanf(line.c_str(), "profdumphi %511s", fp) == 1) {
            FILE *f = fopen(fp, "wb");
            if (!f) {
                control_reply("ERR open\n");
            } else {
                size_t gw = fwrite(perf_profile_hi, sizeof(perf_profile_hi), 1, f);
                fclose(f);
                control_reply("%s profdumphi %zu\n", gw == 1 ? "OK" : "ERR", sizeof(perf_profile_hi));
            }
        } else {
            control_reply("ERR args\n");
        }
    } else if (line.rfind("profdump ", 0) == 0) {
        char fp[512];
        if (sscanf(line.c_str(), "profdump %511s", fp) == 1) {
            FILE *f = fopen(fp, "wb");
            if (!f) {
                control_reply("ERR open\n");
            } else {
                size_t gw = fwrite(perf_profile_hist, sizeof(perf_profile_hist), 1, f);
                fclose(f);
                control_reply("%s profdump %zu\n", gw == 1 ? "OK" : "ERR", sizeof(perf_profile_hist));
            }
        } else {
            control_reply("ERR args\n");
        }
    } else if (line == "ping") {
        control_reply("pong\n");
    } else if (!line.empty()) {
        control_reply("ERR cmd\n");
    }
}

static void control_poll()
{
    if (control_port <= 0)
        return;

    control_tick++;

    if (control_listen < 0) {
        control_listen = socket(AF_INET, SOCK_STREAM, 0);
        if (control_listen < 0)
            return;
        int one = 1;
        setsockopt(control_listen, SOL_SOCKET, SO_REUSEADDR, &one, sizeof(one));
        struct sockaddr_in addr = {};
        addr.sin_family = AF_INET;
        addr.sin_port = htons((uint16_t)control_port);
        addr.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
        if (bind(control_listen, (struct sockaddr *)&addr, sizeof(addr)) < 0 ||
            listen(control_listen, 1) < 0) {
            close(control_listen);
            control_listen = -1;
            control_port = 0;
            return;
        }
        fcntl(control_listen, F_SETFL, fcntl(control_listen, F_GETFL) | O_NONBLOCK);
        fprintf(stderr, "control: listening on 127.0.0.1:%d\n", control_port);
        fflush(stderr);
    }

    if (control_client < 0) {
        control_client = accept(control_listen, nullptr, nullptr);
        if (control_client >= 0)
            fcntl(control_client, F_SETFL, fcntl(control_client, F_GETFL) | O_NONBLOCK);
    }

    if (control_client >= 0) {
        for (;;) {
            char buf[512];
            ssize_t n = recv(control_client, buf, sizeof(buf), 0);
            if (n > 0) {
                control_buf.append(buf, (size_t)n);
            } else if (n == 0) {
                close(control_client);
                control_client = -1;
                control_buf.clear();
                break;
            } else {
                if (errno != EAGAIN && errno != EWOULDBLOCK) {
                    close(control_client);
                    control_client = -1;
                    control_buf.clear();
                }
                break;
            }
            size_t pos;
            while ((pos = control_buf.find('\n')) != std::string::npos) {
                std::string line = control_buf.substr(0, pos);
                if (!line.empty() && line.back() == '\r')
                    line.pop_back();
                control_buf.erase(0, pos + 1);
                control_handle_line(line);
            }
        }
    }

    auto now = std::chrono::steady_clock::now();
    for (size_t i = 0; i < pending_keys.size();) {
        if (now >= pending_keys[i].release) {
            ::keypad_set_key(pending_keys[i].row, pending_keys[i].col, false);
            pending_keys.erase(pending_keys.begin() + i);
        } else {
            i++;
        }
    }

    for (size_t i = 0; i < vtap_keys.size();) {
        if (control_tick >= vtap_keys[i].due_tick) {
            ::keypad_set_key(vtap_keys[i].row, vtap_keys[i].col, false);
            vtap_keys.erase(vtap_keys.begin() + i);
        } else {
            i++;
        }
    }

    if (perf_tick_pending && control_tick >= perf_tick_due) {
        perf_tick_pending = false;
        control_reply("PERF insns=%llu extra=%llu uncached=%llu ticks=%llu\n",
                      perf_insn_count, perf_extra_cycles, perf_uncached_reads,
                      control_tick);
    }

    if (run_pending && control_tick >= run_target_tick) {
        run_pending = false;
        control_reply("OK run ticks=%llu\n", control_tick);
    }

    if (synctick_active && control_tick % synctick_mod == 0) {
        synctick_active = false;
        control_reply("TICK=%llu\n", control_tick);
    }

    if (synctap_pending && control_tick % synctap_mod == 0) {
        synctap_pending = false;
        control_begin_tapwait(synctap_row, synctap_col, synctap_hold,
                              synctap_min_ticks, synctap_idle_pc);
    }

    if (tapwait_active && control_tick >= tapwait_min_tick) {
        if (arm.reg[15] == tapwait_idle_pc) {
            tapwait_idle_count++;
            if (tapwait_idle_count >= 2) {
                tapwait_active = false;
                control_reply("PERF insns=%llu extra=%llu uncached=%llu ticks=%llu start=%llu\n",
                              perf_insn_count, perf_extra_cycles,
                              perf_uncached_reads, control_tick,
                              tapwait_start_tick);
            }
        } else {
            tapwait_idle_count = 0;
        }
    }
}

void gui_do_stuff(bool wait)
{
    (void)wait;
    control_poll();
}

/* Direct BOOT2 boot (--boot2), mirroring nspire_emu's /B option.  BOOT2 is
 * re-loaded on every reset because SDRAM is cleared.  A minimal fake BOOT1
 * service table is installed as well: BOOT2 calls it for the secure pointer
 * table; a plain "bx lr" stub makes the call return, which is enough to reach
 * the OS loader (the loader's own failure is handled by the test harness). */
static void headless_boot2_reset()
{
    if (boot2_image.empty())
        return;

    uint8_t *target = (uint8_t *)phys_mem_ptr(boot2_base, (uint32_t)boot2_image.size());
    if (target)
        memcpy(target, boot2_image.data(), boot2_image.size());
    if (patch_wipe)
        apply_wipe_patch();

    /* BOOT1 service table: pointers at 0x10000, Thumb stubs at 0x10020. */
    static const struct {
        uint32_t ptrs[8];
        uint16_t code[16];
    } fake_boot1 = {
        { 0x10021, 0x10025, 0x10029, 0x10031, 0x10039, 0x10040, 0x10023, 0x10023 },
        { 0x6800, 0x4770, 0x6001, 0x4770, 0x6802, 0x430A, 0x6002, 0x4770,
          0x6802, 0x438A, 0x6002, 0x4770, 0x6802, 0x404A, 0x6002, 0x4770 }
    };
    uint8_t *rom = (uint8_t *)mem_areas[0].ptr;
    memcpy(rom + 0x10000, &fake_boot1, sizeof(fake_boot1));
    /* Service 5 is entered in ARM mode (pointer is even): ARM "bx lr". */
    *(uint32_t *)(rom + 0x10040) = 0xE12FFF1E;

    /* BOOT1 shared block: key map and the service-table pointer. */
    uint8_t *shared = (uint8_t *)phys_mem_ptr(0xA4012EB0, 0x200);
    if (shared) {
        memcpy(shared + 0x1C, keypad.key_map, 0x12);
        *(uint32_t *)(shared + 0x38) = 0x10000;
    }

    arm.reg[15] = boot2_base;
}

void do_stuff(int i)
{
}

void gui_debug_printf(const char *fmt, ...)
{
    va_list ap;
    va_start(ap, fmt);

    gui_debug_vprintf(fmt, ap);

    va_end(ap);
}

void gui_debug_vprintf(const char *fmt, va_list ap)
{
    vprintf(fmt, ap);
}

void gui_status_printf(const char *fmt, ...)
{
    va_list ap;
    va_start(ap, fmt);

    gui_debug_vprintf(fmt, ap);

    putchar('\n');

    va_end(ap);
}

void gui_perror(const char *msg)
{
    gui_debug_printf("%s: %s\n", msg, strerror(errno));
}

void gui_debugger_entered_or_left(bool entered) {}

void gui_debugger_request_input(debug_input_cb callback)
{
    if(!callback) return;
    static char debug_in[40];
    fgets(debug_in, sizeof(debug_in), stdin);
    callback(debug_in);
}

void gui_putchar(char c) { putc(c, stdout); }
int gui_getchar() { return -1; }
void gui_set_busy(bool busy) {}
void gui_show_speed(double d) {}
void gui_usblink_changed(bool state) {}
void throttle_timer_off() {}
void throttle_timer_on() {}
void throttle_timer_wait(unsigned int usec) {
    /* Headless normally runs as fast as possible for test throughput.  Set
     * FB_HEADLESS_REALTIME=1 to honor the 100Hz virtual throttle like GUI
     * builds, which is required for meaningful wall-clock timing comparison
     * against real hardware. */
    if (getenv("FB_HEADLESS_REALTIME"))
        usleep(usec);
}

static const char OPT_BOOT1[]              = "--boot1";
static const char OPT_FLASH[]              = "--flash";
static const char OPT_SNAPSHOT[]           = "--snapshot";
static const char OPT_RAMPAYLOAD[]         = "--rampayload";
static const char OPT_RAMPAYLOAD_ADDR[]    = "--rampayload-address";
static const char OPT_BOOT2[]              = "--boot2";
static const char OPT_BOOT2_ADDR[]         = "--boot2-address";
static const char OPT_OS_IMAGE[]           = "--os-image";
static const char OPT_OS_ADDR[]            = "--os-address";
static const char OPT_USBIP_PORT[]         = "--usbip-port";
static const char OPT_DEBUG_ON_START[]     = "--debug-on-start";
static const char OPT_DEBUG_ON_WARN[]      = "--debug-on-warn";
static const char OPT_PRINT_ON_WARN[]      = "--print-on-warn";
static const char OPT_DIAGS[]              = "--diags";
static const char OPT_PORT_GDB[]           = "--port-gdb";
static const char OPT_CONTROL_PORT[]       = "--control-port";
static const char OPT_CONTROL_WAIT_MS[]    = "--control-wait-ms";
static const char OPT_HELP[]               = "--help";
static const uint32_t default_rampayload_base = 0x10000000;

void show_help_menu(void)
{
	fprintf(stderr, "firebird-headless:\n");
	fprintf(stderr, "  %-24s Show this help menu\n", OPT_HELP);
	fprintf(stderr, "  %-24s Path to Boot1 image (required)\n", OPT_BOOT1);
	fprintf(stderr, "  %-24s Path to Flash image (required)\n", OPT_FLASH);
	fprintf(stderr, "  %-24s Path to snapshot image (optional)\n", OPT_SNAPSHOT);
	fprintf(stderr, "  %-24s Path to RAM payload (optional)\n", OPT_RAMPAYLOAD);
	fprintf(stderr, "  %-24s Address to load RAM payload at (default: 0x%x)\n",
	       OPT_RAMPAYLOAD_ADDR, default_rampayload_base);
	fprintf(stderr, "  %-24s Path to decompressed BOOT2 (direct boot, reloaded on reset)\n", OPT_BOOT2);
	fprintf(stderr, "  %-24s BOOT2 load address (default: 0x11800000)\n", OPT_BOOT2_ADDR);
	fprintf(stderr, "  %-24s Decrypted OS image for 'injectos' (default: 0x10000000)\n", OPT_OS_IMAGE);
	fprintf(stderr, "  %-24s OS image load address (default: 0x10000000)\n", OPT_OS_ADDR);
	fprintf(stderr, "  %-24s Native USB/IP server port (0 = disabled)\n", OPT_USBIP_PORT);
	fprintf(stderr, "  %-24s Enter debugger on start\n", OPT_DEBUG_ON_START);
	fprintf(stderr, "  %-24s Enter debugger on warnings\n", OPT_DEBUG_ON_WARN);
	fprintf(stderr, "  %-24s Print warnings to console\n", OPT_PRINT_ON_WARN);
	fprintf(stderr, "  %-24s Use diagnostics boot order\n", OPT_DIAGS);
	fprintf(stderr, "  %-24s Listen for a GDB stub on this TCP port\n", OPT_PORT_GDB);
	fprintf(stderr, "  %-24s Listen for headless control commands (key/screen/status)\n", OPT_CONTROL_PORT);
	fprintf(stderr, "  %-24s Process control commands for N ms before boot (key hold tests)\n", OPT_CONTROL_WAIT_MS);
}

int main(int argc, char *argv[])
{
	const char *boot1 = nullptr, *flash = nullptr, *snapshot = nullptr, *rampayload = nullptr;
	const char *boot2_path = nullptr;
	const char *os_path = nullptr;
	uint32_t rampayload_base = default_rampayload_base;
	unsigned port_gdb = 0;
	int usbip_port = 0;
	int control_wait_ms = 0;

	for(int argi = 1; argi < argc; ++argi)
	{
		if(strcmp(argv[argi], OPT_BOOT1) == 0)
			boot1 = argv[++argi];
		else if(strcmp(argv[argi], OPT_FLASH) == 0)
			flash = argv[++argi];
		else if(strcmp(argv[argi], OPT_SNAPSHOT) == 0)
			snapshot = argv[++argi];
		else if(strcmp(argv[argi], OPT_RAMPAYLOAD) == 0)
			rampayload = argv[++argi];
		else if(strcmp(argv[argi], OPT_RAMPAYLOAD_ADDR) == 0)
			rampayload_base = strtol(argv[++argi], nullptr, 0);
		else if(strcmp(argv[argi], OPT_BOOT2) == 0)
			boot2_path = argv[++argi];
		else if(strcmp(argv[argi], OPT_BOOT2_ADDR) == 0)
			boot2_base = (uint32_t)strtoul(argv[++argi], nullptr, 0);
		else if(strcmp(argv[argi], OPT_OS_IMAGE) == 0)
			os_path = argv[++argi];
		else if(strcmp(argv[argi], OPT_OS_ADDR) == 0)
			os_base = (uint32_t)strtoul(argv[++argi], nullptr, 0);
		else if(strcmp(argv[argi], OPT_USBIP_PORT) == 0)
			usbip_port = (int)strtol(argv[++argi], nullptr, 0);
		else if(strcmp(argv[argi], OPT_DEBUG_ON_START) == 0)
			debug_on_start = true;
		else if(strcmp(argv[argi], OPT_DEBUG_ON_WARN) == 0)
			debug_on_warn = true;
		else if(strcmp(argv[argi], OPT_PRINT_ON_WARN) == 0)
			print_on_warn = true;
		else if(strcmp(argv[argi], OPT_DIAGS) == 0)
			boot_order = ORDER_DIAGS;
		else if(strcmp(argv[argi], OPT_PORT_GDB) == 0)
			port_gdb = (unsigned)strtoul(argv[++argi], nullptr, 0);
		else if(strcmp(argv[argi], OPT_CONTROL_PORT) == 0)
			control_port = (int)strtol(argv[++argi], nullptr, 0);
		else if(strcmp(argv[argi], OPT_CONTROL_WAIT_MS) == 0)
			control_wait_ms = (int)strtol(argv[++argi], nullptr, 0);
		else if (strcmp(argv[argi], OPT_HELP) == 0)
		{
			show_help_menu();
			return 0;
		}
		else
		{
			fprintf(stderr, "Unknown argument '%s'.\n", argv[argi]);
			show_help_menu();
			return 1;
		}
	}

	if (!boot1 || !flash)
	{
		fprintf(stderr, "You need to specify at least Boot1 and Flash images.\n");
		show_help_menu();
		return 2;
	}

	path_boot1 = boot1;
	path_flash = flash;

	if (boot2_path)
	{
		FILE *f = fopen(boot2_path, "rb");
		if (!f)
		{
			perror(boot2_path);
			return 3;
		}
		fseek(f, 0, SEEK_END);
		long size = ftell(f);
		rewind(f);
		if (size <= 0)
		{
			fprintf(stderr, "Empty BOOT2 image\n");
			fclose(f);
			return 3;
		}
		boot2_image.resize((size_t)size);
		if (fread(boot2_image.data(), (size_t)size, 1, f) != 1)
		{
			perror("Could not read BOOT2 image");
			fclose(f);
			return 4;
		}
		fclose(f);
	}

	if (os_path)
	{
		FILE *f = fopen(os_path, "rb");
		if (!f)
		{
			perror(os_path);
			return 3;
		}
		fseek(f, 0, SEEK_END);
		long size = ftell(f);
		rewind(f);
		if (size <= 0)
		{
			fprintf(stderr, "Empty OS image\n");
			fclose(f);
			return 3;
		}
		os_image.resize((size_t)size);
		if (fread(os_image.data(), (size_t)size, 1, f) != 1)
		{
			perror("Could not read OS image");
			fclose(f);
			return 4;
		}
		fclose(f);
	}

	fidelity_init();
	/* R5: deterministic interpreter-path runs can disable JIT translation
	 * with FB_HEADLESS_NO_TRANSLATE=1 (also toggleable via `translate`). */
	if (getenv("FB_HEADLESS_NO_TRANSLATE"))
		do_translate = false;

	if(!emu_start(port_gdb, 0, snapshot))
		return 1;

	if (usbip_port > 0)
		usbip_start(usbip_port);

	if (!boot2_image.empty())
	{
		add_reset_proc(headless_boot2_reset);
		headless_boot2_reset();
	}

	if(rampayload && boot2_image.empty())
	{
		FILE *f = fopen(rampayload, "rb");
		if(!f)
		{
			perror("Could not open RAM payload");
			return 3;
		}

		fseek(f, 0, SEEK_END);
		size_t size = ftell(f);
		rewind(f);

		void *target = phys_mem_ptr(rampayload_base, size);
		if(!target)
		{
			fprintf(stderr, "RAM payload too big");
			return 5;
		}

		if(fread(target, size, 1, f) != 1)
		{
			perror("Could not read RAM payload");
			return 4;
		}

		fclose(f);

		// Jump to payload
		arm.reg[15] = rampayload_base;
	}

	/* Opt-in pre-boot control window: lets tests hold keypad keys before
	 * Boot1 scans them (normal turbo emulation can pass the scan before the
	 * host control socket has even connected). */
	if (control_wait_ms > 0) {
		auto wait_end = std::chrono::steady_clock::now() +
		                std::chrono::milliseconds(control_wait_ms);
		while (std::chrono::steady_clock::now() < wait_end) {
			control_poll();
			usleep(1000);
		}
	}

	turbo_mode = getenv("FB_HEADLESS_REALTIME") == nullptr;
	emu_loop(false);

	return 0;
}
