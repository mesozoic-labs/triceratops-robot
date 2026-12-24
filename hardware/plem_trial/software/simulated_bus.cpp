// SPDX-License-Identifier: Apache-2.0
//
// A simulated EtherCAT line. It stands in for the library of the IgH EtherCAT master (ecrt.h), so PLEM runs unchanged
// from the drive file down to the frame, without a network card, a kernel module, root rights or a motor.
// run_simulated.sh builds it and shows how it is loaded.
//
//   SIM_DRIVES   x4, x6 or x4,x6: the drives in the order of the cable
//   SIM_PRODUCT  the product code they report. The real ones report 0
//   SIM_LOCKED   1: the outputs are locked on the lever arm. Otherwise they turn freely
//   SIM_MISSED   after so many cycles without a frame the drive stops by itself. 4 if not given
//   SIM_DIR      a folder. The library writes two files in it:
//                bus.csv   a line for each change in what a drive receives or answers
//                torque    the torque at each output, as a curve that sim_teensy.py reads
//                While one of these files exists in it, something fails:
//                cut_0, cut_1       the cable in front of this drive is cut: it and those behind it get no frames
//                fault_0, fault_1   this drive reports a fault
//
// From the maker's papers: identity, objects and their defaults, statuswords, 1000 per mille = rated current, counts
// per turn, 4 missed cycles, "a fault reset restarts the drive", inertia and friction. Everything under "Assumed" is a
// guess, because nobody has published it. So a run shows what PLEM does. It does not show what the motor does.

#include <ecrt.h>
#include <fcntl.h>
#include <sys/mman.h>
#include <unistd.h>

#include <cerrno>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <ctime>
#include <map>
#include <string>
#include <vector>

namespace {

struct Kind {
    const char* name;
    double rated_nm;  // the torque of 1000 per mille
    double inertia;   // kg·m² at the output: the maker's figure times the gear ratio squared. The X4's may be a tenth
                      // of it, because the maker mixes up units elsewhere. The motor rig decides (cad/rig/README.md)
    double friction;  // N·m that turn the output without power
};
constexpr Kind kKinds[] = {{"x4", 10.98, 0.82e-4 * 36 * 36, 0.2}, {"x6", 19.95, 0.66e-4 * 19.612 * 19.612, 1.6}};
constexpr double kCountsPerRad = 131072 / (2 * M_PI);

// Assumed.
constexpr int64_t kDeadTimeNs = 300'000;         // from the drive's sync pulse to the first change of the torque
constexpr double kRiseS = 0.0005;                // from there it follows 1 - exp(-t / kRiseS)
constexpr double kFollowS = 0.005;               // how fast speed and angle follow their targets
constexpr int64_t kToOperationNs = 300'000'000;  // from the first frame to the state OP
constexpr int64_t kRestartNs = 1'000'000'000;    // the restart after a fault reset
// Also assumed: a drive that stops by itself, or that receives 0x0007 or 0x0006, lets go of the torque at once.

struct Entry { uint16_t index; uint8_t subindex; uint8_t bits; };
struct Image { uint16_t pdo; std::vector<Entry> entries; size_t begin; };  // what one drive has in the frame
using Values = std::map<uint16_t, int64_t>;                                // object -> value

/// The torque at one output: `from` until t0, then towards `to`. sim_teensy.py reads this structure from the file.
struct Curve {
    volatile uint64_t writes;  // odd while it is being changed
    volatile int64_t t0_ns;
    volatile double from, to, rise_s;
};

double torque_at(const Curve& c, int64_t t) {
    return t <= c.t0_ns ? c.from : c.to + (c.from - c.to) * std::exp(-double(t - c.t0_ns) * 1e-9 / c.rise_s);
}

enum class State : uint16_t {  // the statuswords of the maker's manual; the last two are the standard's
    kSwitchOnDisabled = 0x0250, kReady = 0x0231, kSwitchedOn = 0x0233, kEnabled = 0x0237,
    kQuickStop = 0x0217, kFault = 0x0218,
};

struct Drive {
    const Kind* kind = nullptr;
    Curve* curve = nullptr;
    std::map<uint32_t, std::pair<uint8_t, uint32_t>> objects;  // index << 8 | subindex -> bytes, value
    Image images[2];                                           // to the drive, from the drive
    Values targets, prepared, answer;                          // received, for the next frame, in the last frame
    int64_t sync_shift_ns = 0, pulse_ns = 0, frame_ns = 0, first_frame_ns = 0, back_at_ns = 0;
    bool operational = false, reached = true;                  // reached: the last frame came through
    State state = State::kSwitchOnDisabled;
    uint16_t controlword = 0, error = 0;
    int mode = 0;
    double angle = 0.02, speed = 0;                            // rad, rad/s
    std::string last_line;

    void load_defaults();
    void set_torque(double target, int64_t from_ns);
    void pulse(int64_t when_ns);
    void take_over(int64_t when_ns);
    void log(int64_t when_ns, const char* event);
};

struct Bus {
    std::vector<Drive> drives;
    std::vector<uint8_t> frame;
    std::string folder;
    FILE* log = nullptr;
    bool locked = false;
    int missed = 4;
    uint32_t product = 0;
    int64_t cycle_ns = 1'000'000, first_cycle_ns = 0;
};
Bus bus;

int64_t now_ns() {
    timespec t{};
    clock_gettime(CLOCK_MONOTONIC, &t);
    return t.tv_sec * 1'000'000'000LL + t.tv_nsec;
}

/// Whether somebody has put the file "name_0" for the first drive, "name_1" for the second into the folder.
bool wished(const char* name, const Drive& d) {
    return !bus.folder.empty() &&
           access((bus.folder + "/" + name + std::to_string(&d - bus.drives.data())).c_str(), F_OK) == 0;
}

void Drive::load_defaults() {  // MT-Device_260424.xml, for firmware 26042402
    objects = {{0x100900, {4, 0x2e612e6e}},                             // hardware version "n.a."
               {0x100a00, {4, 0x32312e35}},                             // software version "5.12"
               {0x101801, {4, 0x00202008}}, {0x101802, {4, bus.product}}, {0x101804, {4, 0}},
               {0x10f101, {4, 1}}, {0x10f102, {2, 4}},                  // reaction to missed cycles, and their number
               {0x1c3202, {4, 0}}, {0x605a00, {2, 0}}, {0x605b00, {2, 0}}, {0x605c00, {2, 0x10}},
               {0x605e00, {2, 0x20}}, {0x606500, {4, 131072}}, {0x606600, {2, 10}}, {0x607200, {2, 0}},
               {0x608400, {4, 1000000}}, {0x608500, {4, 1000000}}, {0x60c201, {1, 16}}, {0x60c202, {1, 0}},
               {0x650200, {4, 0x6025}}};
}

const Image kDefaultImages[2] = {
    {0x1600, {{0x6040, 0, 16}, {0x607a, 0, 32}, {0x60ff, 0, 32}, {0x6071, 0, 16}, {0x6072, 0, 16}, {0x6060, 0, 8},
              {0x2ffd, 0, 8}}, 0},
    {0x1a00, {{0x6041, 0, 16}, {0x6064, 0, 32}, {0x606c, 0, 32}, {0x6077, 0, 16}, {0x603f, 0, 16}, {0x6061, 0, 8},
              {0x2ffe, 0, 8}}, 0}};

void Drive::set_torque(double target, int64_t from_ns) {
    if (target == curve->to) return;
    const double before = torque_at(*curve, from_ns);
    curve->writes = curve->writes + 1;
    __sync_synchronize();
    curve->t0_ns = from_ns;
    curve->from = before;
    curve->to = target;
    __sync_synchronize();
    curve->writes = curve->writes + 1;
}

State next_state(State state, uint16_t before, uint16_t word) {
    if (state == State::kFault) return (word & 0x80) && !(before & 0x80) ? State::kSwitchOnDisabled : state;
    if (!(word & 0x02)) return State::kSwitchOnDisabled;                        // bit 1 off: disable voltage
    if (!(word & 0x04)) {                                                       // bit 2 off: quick stop
        return state == State::kEnabled || state == State::kQuickStop ? State::kQuickStop : State::kSwitchOnDisabled;
    }
    switch (word & 0x0f) {
        case 0x06: return State::kReady;
        case 0x07: return state == State::kSwitchOnDisabled ? state : State::kSwitchedOn;
        case 0x0f: return state == State::kSwitchOnDisabled ? state : State::kEnabled;
        default: return state;
    }
}

/// The next speed of a free shaft. Friction brakes it, but never turns it back.
double pushed(double speed, double torque, const Kind& kind, double cycle) {
    const double without = speed + torque / kind.inertia * cycle, rubbed = kind.friction / kind.inertia * cycle;
    return std::fabs(without) <= rubbed ? 0 : without - std::copysign(rubbed, without);
}

/// The drive's sync pulse: it acts on the targets of the last frame and prepares its answer for the next one.
void Drive::take_over(int64_t when_ns) {
    const double cycle = double(bus.cycle_ns) * 1e-9, follow = 1 - std::exp(-cycle / kFollowS);
    const auto word = uint16_t(targets[0x6040]);
    const State before = state;
    state = next_state(state, controlword, word);
    if (before == State::kFault && state != before) {                           // "a fault reset restarts the drive"
        load_defaults();
        operational = false;
        first_frame_ns = 0;
        back_at_ns = when_ns + kRestartNs;
        error = 0;
        log(when_ns, "fault reset: restarts");
    }
    controlword = word;
    mode = int8_t(targets[0x6060]);

    double torque = 0;
    if (state == State::kEnabled && mode == 10) {                               // cst
        torque = int16_t(targets[0x6071]) / 1000.0 * kind->rated_nm;
        speed = pushed(speed, torque_at(*curve, when_ns), *kind, cycle);
    } else if (state == State::kEnabled && (mode == 8 || mode == 9)) {          // csp, csv
        const double wanted = mode == 8 ? (int32_t(targets[0x607a]) / kCountsPerRad - angle) * follow / cycle
                                        : speed + (int32_t(targets[0x60ff]) / kCountsPerRad - speed) * follow;
        torque = kind->inertia * (wanted - speed) / cycle + (speed ? std::copysign(kind->friction, speed) : 0);
        speed = wanted;
    } else if (state == State::kQuickStop) {                                    // 0x605A = 0: brake, then switch off
        const double step = objects[0x608500].second / kCountsPerRad * cycle;
        if (std::fabs(speed) <= step) state = State::kSwitchOnDisabled;
        speed -= std::copysign(std::min(step, std::fabs(speed)), speed);
    } else {
        speed = pushed(speed, 0, *kind, cycle);
    }
    if (bus.locked) speed = 0;
    angle += speed * cycle;
    set_torque(torque, when_ns + kDeadTimeNs);

    prepared = {{0x6041, int64_t(state)}, {0x6064, std::llround(angle * kCountsPerRad)},
                {0x606c, std::llround(speed * kCountsPerRad)}, {0x603f, error},
                {0x6077, std::lround(torque_at(*curve, when_ns) / kind->rated_nm * 1000)},
                {0x6061, state == State::kFault ? 0 : mode}};                   // the manual: 0 in a fault
}

void Drive::pulse(int64_t when_ns) {
    pulse_ns = when_ns;
    if (!operational) return;
    if (when_ns - frame_ns > bus.missed * bus.cycle_ns) {
        operational = false;
        first_frame_ns = 0;
        state = State::kSwitchOnDisabled;
        controlword = 0;
        set_torque(0, when_ns);
        log(when_ns, "no frames: stops by itself");
        return;
    }
    // Only in a pulse to come. One that is caught up on is older than the file.
    if (state != State::kFault && when_ns > now_ns() && wished("fault_", *this)) {
        state = State::kFault;
        error = 0x1000;                                                         // the motor is too hot
    }
    take_over(when_ns);
    log(when_ns, "");
}

void Drive::log(int64_t when_ns, const char* event) {
    if (!bus.log) return;
    char text[160];
    std::snprintf(text, sizeof text, "%d,0x%04x,%d,%d,%d,%d,0x%04x,%s", int(this - bus.drives.data()),
                  unsigned(targets[0x6040] & 0xffff), int(targets[0x6060]), int(int32_t(targets[0x607a])),
                  int(int32_t(targets[0x60ff])), int(int16_t(targets[0x6071])), unsigned(state), event);
    if (last_line == text) return;
    last_line = text;
    std::fprintf(bus.log, "%lld,%lld,%s,%.6f,%.4f,%.3f\n", static_cast<long long>(when_ns),
                 static_cast<long long>(frame_ns), text, angle, speed, curve->to);
}

/// Moves the bytes of one drive between the frame and its values.
void exchange(Image& image, Values& values, bool into_frame) {
    size_t at = image.begin;
    for (const Entry& e : image.entries) {
        if (into_frame) {
            const int64_t value = values[e.index];
            std::memcpy(&bus.frame[at], &value, e.bits / 8);
        } else {
            values[e.index] = 0;
            std::memcpy(&values[e.index], &bus.frame[at], e.bits / 8);
        }
        at += e.bits / 8;
    }
}

Drive& drive_of(const ec_slave_config_t* sc) {
    return *reinterpret_cast<Drive*>(const_cast<ec_slave_config_t*>(sc));
}

int set_object(ec_slave_config_t* sc, uint16_t index, uint8_t subindex, uint8_t size, uint32_t value) {
    drive_of(sc).objects[uint32_t(index) << 8 | subindex] = {size, value};
    return 0;
}

const char* setting(const char* name, const char* otherwise) {
    const char* value = std::getenv(name);
    return value ? value : otherwise;
}

}  // namespace

// ----- what PLEM calls before the first frame ------------------------------------------------------------------------

ec_master_t* ecrt_request_master(unsigned int) {
    bus = Bus{};
    bus.folder = setting("SIM_DIR", "");
    bus.product = uint32_t(std::strtoul(setting("SIM_PRODUCT", "0"), nullptr, 0));
    bus.locked = std::atoi(setting("SIM_LOCKED", "0")) == 1;
    bus.missed = std::atoi(setting("SIM_MISSED", "4"));
    const std::string names = std::string(",") + setting("SIM_DRIVES", "x4") + ",";
    for (size_t at = 0, end; (end = names.find(',', at + 1)) != std::string::npos; at = end) {
        for (const Kind& kind : kKinds) {
            if (names.substr(at + 1, end - at - 1) == kind.name) bus.drives.emplace_back().kind = &kind;
        }
    }
    const size_t bytes = sizeof(Curve) * bus.drives.size();
    void* curves = MAP_FAILED;
    if (!bus.folder.empty()) {
        bus.log = std::fopen((bus.folder + "/bus.csv").c_str(), "w");
        const int file = open((bus.folder + "/torque").c_str(), O_RDWR | O_CREAT | O_TRUNC, 0644);
        if (file >= 0 && ftruncate(file, off_t(bytes)) == 0) {
            curves = mmap(nullptr, bytes, PROT_READ | PROT_WRITE, MAP_SHARED, file, 0);
        }
        if (file >= 0) close(file);
    }
    if (curves == MAP_FAILED) curves = std::calloc(1, bytes);
    for (size_t i = 0; i < bus.drives.size(); ++i) {
        Drive& d = bus.drives[i];
        d.curve = static_cast<Curve*>(curves) + i;
        d.curve->rise_s = kRiseS;
        for (int way : {0, 1}) d.images[way] = kDefaultImages[way];
        d.load_defaults();
    }
    if (bus.log) {
        setvbuf(bus.log, nullptr, _IOLBF, 0);
        std::fputs("pulse_ns,frame_ns,drive,controlword,mode,target_position,target_velocity,target_torque,"
                   "statusword,event,angle_rad,speed_rad_s,torque_nm\n", bus.log);
    }
    return reinterpret_cast<ec_master_t*>(&bus);
}

void ecrt_release_master(ec_master_t*) {
    for (Drive& d : bus.drives) d.log(now_ns(), "the program let go of the bus");
}

int ecrt_master(ec_master_t*, ec_master_info_t* info) {
    *info = {};
    info->slave_count = unsigned(bus.drives.size());
    info->link_up = 1;
    return 0;
}

int ecrt_master_get_slave(ec_master_t*, uint16_t position, ec_slave_info_t* info) {
    if (position >= bus.drives.size()) return -EINVAL;
    *info = {};
    info->position = position;
    info->vendor_id = 0x00202008;
    info->product_code = bus.product;
    info->revision_number = 0x00010000;
    info->al_state = 2;
    info->sync_count = 4;
    std::strcpy(info->name, "MT_Device");
    return 0;
}

int ecrt_master_get_sync_manager(ec_master_t*, uint16_t position, uint8_t sm, ec_sync_info_t* info) {
    if (position >= bus.drives.size() || sm > 3) return -EINVAL;
    *info = {};
    info->index = sm;
    info->dir = sm % 2 ? EC_DIR_INPUT : EC_DIR_OUTPUT;
    info->n_pdos = sm >= 2;
    info->watchdog_mode = sm == 2 ? EC_WD_ENABLE : EC_WD_DISABLE;
    return 0;
}

int ecrt_master_get_pdo(ec_master_t*, uint16_t position, uint8_t sm, uint16_t, ec_pdo_info_t* info) {
    const Image& image = bus.drives.at(position).images[sm - 2];
    *info = {image.pdo, unsigned(image.entries.size()), nullptr};
    return 0;
}

int ecrt_master_get_pdo_entry(ec_master_t*, uint16_t position, uint8_t sm, uint16_t, uint16_t n,
                              ec_pdo_entry_info_t* info) {
    const Entry& entry = bus.drives.at(position).images[sm - 2].entries.at(n);
    *info = {entry.index, entry.subindex, entry.bits};
    return 0;
}

int ecrt_master_sdo_upload(ec_master_t*, uint16_t position, uint16_t index, uint8_t subindex, uint8_t* target,
                           size_t size, size_t* result_size, uint32_t* abort_code) {
    const auto& objects = bus.drives.at(position).objects;
    const auto found = objects.find(uint32_t(index) << 8 | subindex);
    if (found == objects.end()) {
        *abort_code = 0x06020000;  // the object does not exist
        return -EIO;
    }
    *result_size = found->second.first;
    std::memcpy(target, &found->second.second, std::min(size, *result_size));
    return 0;
}

ec_domain_t* ecrt_master_create_domain(ec_master_t*) { return reinterpret_cast<ec_domain_t*>(&bus.frame); }

ec_slave_config_t* ecrt_master_slave_config(ec_master_t*, uint16_t, uint16_t position, uint32_t, uint32_t) {
    return position < bus.drives.size() ? reinterpret_cast<ec_slave_config_t*>(&bus.drives[position]) : nullptr;
}

int ecrt_slave_config_pdos(ec_slave_config_t* sc, unsigned int n, const ec_sync_info_t syncs[]) {
    for (unsigned int i = 0; i < n && syncs[i].index != 0xff; ++i) {
        if (syncs[i].index < 2 || syncs[i].index > 3 || syncs[i].n_pdos != 1) continue;
        const ec_pdo_info_t& pdo = syncs[i].pdos[0];
        Image& image = drive_of(sc).images[syncs[i].index - 2];
        image = {pdo.index, {}, 0};
        for (unsigned int e = 0; e < pdo.n_entries; ++e) {
            image.entries.push_back({pdo.entries[e].index, pdo.entries[e].subindex, pdo.entries[e].bit_length});
        }
    }
    return 0;
}

int ecrt_slave_config_sdo8(ec_slave_config_t* sc, uint16_t index, uint8_t subindex, uint8_t value) {
    return set_object(sc, index, subindex, 1, value);
}
int ecrt_slave_config_sdo16(ec_slave_config_t* sc, uint16_t index, uint8_t subindex, uint16_t value) {
    return set_object(sc, index, subindex, 2, value);
}
int ecrt_slave_config_sdo32(ec_slave_config_t* sc, uint16_t index, uint8_t subindex, uint32_t value) {
    return set_object(sc, index, subindex, 4, value);
}

int ecrt_slave_config_dc(ec_slave_config_t* sc, uint16_t, uint32_t, int32_t shift, uint32_t, int32_t) {
    drive_of(sc).sync_shift_ns = shift;
    return 0;
}

int ecrt_domain_reg_pdo_entry_list(ec_domain_t*, const ec_pdo_entry_reg_t* wanted) {
    size_t bytes = 0;
    for (Drive& d : bus.drives) {
        for (Image& image : d.images) {
            image.begin = bytes;
            for (const Entry& e : image.entries) bytes += e.bits / 8;
        }
    }
    bus.frame.assign(bytes, 0);
    for (; wanted->index; ++wanted) {
        bool found = false;
        for (const Image& image : bus.drives.at(wanted->position).images) {
            size_t at = image.begin;
            for (const Entry& e : image.entries) {
                if (e.index == wanted->index && e.subindex == wanted->subindex) {
                    *wanted->offset = unsigned(at);
                    if (wanted->bit_position) *wanted->bit_position = 0;
                    found = true;
                }
                at += e.bits / 8;
            }
        }
        if (!found) return -ENOENT;
    }
    return 0;
}

size_t ecrt_domain_size(const ec_domain_t*) { return bus.frame.size(); }
uint8_t* ecrt_domain_data(const ec_domain_t*) { return bus.frame.data(); }
int ecrt_master_select_reference_clock(ec_master_t*, ec_slave_config_t*) { return 0; }
int ecrt_master_set_send_interval(ec_master_t*, size_t us) { bus.cycle_ns = int64_t(us) * 1000; return 0; }
int ecrt_master_activate(ec_master_t*) { return 0; }

// ----- what PLEM calls in every cycle --------------------------------------------------------------------------------

int ecrt_master_application_time(ec_master_t*, uint64_t t) {
    if (!bus.first_cycle_ns) bus.first_cycle_ns = int64_t(t);
    return 0;
}

int ecrt_master_send(ec_master_t*) {
    const int64_t t = now_ns();
    bool cut = false;
    for (Drive& d : bus.drives) {
        cut = cut || wished("cut_", d);
        d.reached = !cut;
        // The sync pulses lie on a fixed grid from the first cycle on.
        const int64_t first = bus.first_cycle_ns + d.sync_shift_ns;
        const int64_t next = first + (t - first) / bus.cycle_ns * bus.cycle_ns + (t >= first ? bus.cycle_ns : 0);
        if (!d.pulse_ns) d.pulse_ns = next - bus.cycle_ns;
        while (d.pulse_ns + bus.cycle_ns < next) d.pulse(d.pulse_ns + bus.cycle_ns);  // without a new frame before it
        if (!d.reached) continue;
        exchange(d.images[0], d.targets, false);
        d.answer = d.prepared;
        d.frame_ns = t;
        if (!d.first_frame_ns) d.first_frame_ns = t;
        if (!d.operational && t - d.first_frame_ns > kToOperationNs && t > d.back_at_ns) {
            d.operational = true;
            d.log(t, "in OP");
        }
        if (d.pulse_ns < next) d.pulse(next);
    }
    return 0;
}

int ecrt_domain_process(ec_domain_t*) {
    for (Drive& d : bus.drives) {
        if (d.reached && d.operational) exchange(d.images[1], d.answer, true);
    }
    return 0;
}

int ecrt_domain_state(const ec_domain_t*, ec_domain_state_t* state) {
    size_t in_operation = 0;
    for (const Drive& d : bus.drives) in_operation += d.operational && d.reached;
    *state = {};
    state->working_counter = unsigned(3 * in_operation);  // 1 for reading and 2 for writing, per drive
    state->wc_state = in_operation == 0 ? EC_WC_ZERO
                      : in_operation == bus.drives.size() ? EC_WC_COMPLETE : EC_WC_INCOMPLETE;
    return 0;
}

int ecrt_slave_config_state(const ec_slave_config_t* sc, ec_slave_config_state_t* state) {
    const bool operational = drive_of(sc).operational;
    *state = {};
    state->online = 1;
    state->operational = operational;
    state->al_state = operational ? 8 : 4;
    return 0;
}

int ecrt_master_receive(ec_master_t*) { return 0; }
int ecrt_domain_queue(ec_domain_t*) { return 0; }
int ecrt_master_sync_reference_clock(ec_master_t*) { return 0; }
int ecrt_master_sync_slave_clocks(ec_master_t*) { return 0; }
int ecrt_master_sync_monitor_queue(ec_master_t*) { return 0; }
uint32_t ecrt_master_sync_monitor_process(const ec_master_t*) { return 0; }
