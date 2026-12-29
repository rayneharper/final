// explore_ros: RViz replay visualizer for a saved E3 run (display only).
// Own work (E3 visualization aid). Reads a saved run directory
// (config.json + log.csv, e.g. out/runs/e3_seed1) and replays it:
//   /e3/map            nav_msgs/OccupancyGrid  known map rebuilt by replaying
//                      the logged replan-time scans through Simulator::scan
//                      (same sensor interface as the planner; no truth access)
//   /e3/trajectory     nav_msgs/Path           actual trajectory from log.csv
//   /e3/robot_markers  MarkerArray             robot pose/heading + MPC ref point
//   /e3/events         MarkerArray             start / end / plan_failure / target_lost
//   /e3/status         Marker (TEXT)           status: t, coverage, speed, target L
// Does not alter exploration behaviour and is not used by the planner.
#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <fstream>
#include <map>
#include <memory>
#include <sstream>
#include <string>
#include <vector>

#include "rclcpp/rclcpp.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "nav_msgs/msg/occupancy_grid.hpp"
#include "nav_msgs/msg/path.hpp"
#include "visualization_msgs/msg/marker.hpp"
#include "visualization_msgs/msg/marker_array.hpp"

#include "explore_core/known_map.hpp"
#include "explore_core/simulator.hpp"

namespace {

struct Row {
    double t = 0.0;
    double px = 0.0, py = 0.0;
    double vx = 0.0, vy = 0.0;
    double ux = 0.0, uy = 0.0;
    double speed = 0.0;
    double coverage = 0.0, coverage_aux = 0.0;
    int target_cluster = -1;
    double target_L = 0.0;
    int replan = 0;
    std::string trigger;
    double replan_ms = 0.0;
    int truth_collision = 0;
    double clearance = 0.0;
    double s_rem = 0.0;
    double refx = 0.0, refy = 0.0;
    double t_rel = 0.0, traj_T = 0.0;
};

std::vector<std::string> split_csv(const std::string& line) {
    std::vector<std::string> out;
    std::string item;
    std::stringstream ss(line);
    while (std::getline(ss, item, ',')) out.push_back(item);
    return out;
}

// Small helper: first numeric value following  "key":  in a JSON-ish text.
double json_number(const std::string& text, const std::string& key, double def) {
    const std::string pat = "\"" + key + "\"";
    size_t p = text.find(pat);
    if (p == std::string::npos) return def;
    p = text.find(':', p + pat.size());
    if (p == std::string::npos) return def;
    ++p;
    while (p < text.size() && (text[p] == ' ' || text[p] == '\t' || text[p] == '\n')) ++p;
    char* end = nullptr;
    const double v = std::strtod(text.c_str() + p, &end);
    return (end != text.c_str() + p) ? v : def;
}

double lerp(double a, double b, double u) { return a + (b - a) * u; }

}  // namespace

class E3ReplayNode : public rclcpp::Node {
public:
    E3ReplayNode() : rclcpp::Node("e3_replay_rviz") {
        run_dir_ = declare_parameter<std::string>("run_dir", "out/runs/e3_seed1");
        speed_ = declare_parameter<double>("speed", 2.0);
        loop_ = declare_parameter<bool>("loop", true);

        load_run();
        {
            std::string d = run_dir_;
            while (d.size() > 1 && d.back() == '/') d.pop_back();
            const size_t pos = d.find_last_of('/');
            tag_ = (pos == std::string::npos) ? d : d.substr(pos + 1);
        }
        sim_ = std::make_unique<explore::Simulator>(seed_, density_, sensor_cfg_);
        km_ = std::make_unique<explore::KnownMap>(width_, height_, resolution_, inflate_radius_);

        map_pub_ = create_publisher<nav_msgs::msg::OccupancyGrid>(
            "/e3/map", rclcpp::QoS(1).reliable().transient_local());
        path_pub_ = create_publisher<nav_msgs::msg::Path>(
            "/e3/trajectory", rclcpp::QoS(1).reliable().transient_local());
        events_pub_ = create_publisher<visualization_msgs::msg::MarkerArray>(
            "/e3/events", rclcpp::QoS(1).reliable().transient_local());
        robot_pub_ = create_publisher<visualization_msgs::msg::MarkerArray>("/e3/robot_markers", 10);
        status_pub_ = create_publisher<visualization_msgs::msg::Marker>("/e3/status", 10);

        publish_path();
        publish_events();

        t_wall_start_ = std::chrono::steady_clock::now();
        timer_ = create_wall_timer(std::chrono::milliseconds(100), [this]() { tick(); });

        RCLCPP_INFO(get_logger(),
                    "replay %s: seed=%d density=%.3f, %zu log rows, %zu scans, T=%.2f s, "
                    "speed x%.2f, loop=%s",
                    run_dir_.c_str(), seed_, density_, rows_.size(), scan_rows_.size(),
                    rows_.empty() ? 0.0 : rows_.back().t, speed_, loop_ ? "true" : "false");
    }

private:
    void load_run() {
        {
            std::ifstream f(run_dir_ + "/config.json");
            std::stringstream ss;
            ss << f.rdbuf();
            const std::string cfg = ss.str();
            seed_ = static_cast<int>(json_number(cfg, "seed", 1.0));
            density_ = json_number(cfg, "density", 0.12);
            width_ = json_number(cfg, "width", 20.0);
            height_ = json_number(cfg, "height", 10.0);
            resolution_ = json_number(cfg, "resolution", 0.2);
            inflate_radius_ = json_number(cfg, "inflate_radius", 0.4);
            sensor_cfg_.range = json_number(cfg, "range", 4.0);
            sensor_cfg_.num_rays = static_cast<int>(json_number(cfg, "num_rays", 360.0));
        }
        std::ifstream f(run_dir_ + "/log.csv");
        if (!f) {
            RCLCPP_ERROR(get_logger(), "cannot open %s/log.csv", run_dir_.c_str());
            return;
        }
        std::string line;
        std::getline(f, line);  // header
        while (std::getline(f, line)) {
            if (line.empty()) continue;
            const auto c = split_csv(line);
            if (c.size() < 22) continue;
            Row r;
            r.t = std::stod(c[0]);
            r.px = std::stod(c[1]);
            r.py = std::stod(c[2]);
            r.vx = std::stod(c[3]);
            r.vy = std::stod(c[4]);
            r.ux = std::stod(c[5]);
            r.uy = std::stod(c[6]);
            r.speed = std::stod(c[7]);
            r.coverage = std::stod(c[8]);
            r.coverage_aux = std::stod(c[9]);
            r.target_cluster = std::stoi(c[10]);
            r.target_L = std::stod(c[11]);
            r.replan = std::stoi(c[12]);
            r.trigger = c[13];
            r.replan_ms = std::stod(c[14]);
            r.truth_collision = std::stoi(c[15]);
            r.clearance = std::stod(c[16]);
            r.s_rem = std::stod(c[17]);
            r.refx = std::stod(c[18]);
            r.refy = std::stod(c[19]);
            r.t_rel = std::stod(c[20]);
            r.traj_T = std::stod(c[21]);
            if (r.replan) scan_rows_.push_back(rows_.size());
            rows_.push_back(r);
        }
    }

    visualization_msgs::msg::Marker sphere(const rclcpp::Time& stamp, const std::string& ns, int id,
                                           double x, double y, double z, double scale, float r,
                                           float g, float b, float a) const {
        visualization_msgs::msg::Marker m;
        m.header.frame_id = "world";
        m.header.stamp = stamp;
        m.ns = ns;
        m.id = id;
        m.type = visualization_msgs::msg::Marker::SPHERE;
        m.action = visualization_msgs::msg::Marker::ADD;
        m.pose.position.x = x;
        m.pose.position.y = y;
        m.pose.position.z = z;
        m.pose.orientation.w = 1.0;
        m.scale.x = scale;
        m.scale.y = scale;
        m.scale.z = scale;
        m.color.r = r;
        m.color.g = g;
        m.color.b = b;
        m.color.a = a;
        return m;
    }

    visualization_msgs::msg::Marker text(const rclcpp::Time& stamp, const std::string& ns, int id,
                                         double x, double y, double z, double height,
                                         const std::string& s, float r, float g, float b) const {
        visualization_msgs::msg::Marker m;
        m.header.frame_id = "world";
        m.header.stamp = stamp;
        m.ns = ns;
        m.id = id;
        m.type = visualization_msgs::msg::Marker::TEXT_VIEW_FACING;
        m.action = visualization_msgs::msg::Marker::ADD;
        m.pose.position.x = x;
        m.pose.position.y = y;
        m.pose.position.z = z;
        m.pose.orientation.w = 1.0;
        m.scale.z = height;
        m.color.r = r;
        m.color.g = g;
        m.color.b = b;
        m.color.a = 1.0f;
        m.text = s;
        return m;
    }

    void publish_path() {
        nav_msgs::msg::Path path;
        path.header.frame_id = "world";
        path.header.stamp = now();
        path.poses.reserve(rows_.size());
        for (const auto& r : rows_) {
            geometry_msgs::msg::PoseStamped ps;
            ps.header.frame_id = "world";
            ps.header.stamp = path.header.stamp;
            ps.pose.position.x = r.px;
            ps.pose.position.y = r.py;
            ps.pose.orientation.w = 1.0;
            path.poses.push_back(ps);
        }
        path_pub_->publish(path);
    }

    void publish_events() {
        const rclcpp::Time stamp = now();
        visualization_msgs::msg::MarkerArray arr;
        if (rows_.empty()) return;
        int id = 0;
        if (!added_events_) {
            arr.markers.push_back(sphere(stamp, "start", id++, rows_.front().px, rows_.front().py,
                                         0.08, 0.32, 0.1f, 0.9f, 0.1f, 1.0f));
            arr.markers.push_back(text(stamp, "start", 100, rows_.front().px + 0.35,
                                       rows_.front().py + 0.35, 0.4, 0.28, "start",
                                       0.2f, 1.0f, 0.2f));
            arr.markers.push_back(sphere(stamp, "end", id++, rows_.back().px, rows_.back().py, 0.08,
                                         0.32, 0.95f, 0.1f, 0.1f, 1.0f));
            arr.markers.push_back(text(stamp, "end", 101, rows_.back().px + 0.35,
                                       rows_.back().py + 0.35, 0.4, 0.28, "end",
                                       1.0f, 0.25f, 0.25f));
            int fails = 0;
            for (const auto& r : rows_) {
                if (!r.replan) continue;
                if (r.trigger == "plan_failure") {
                    arr.markers.push_back(sphere(stamp, "plan_failure", fails++, r.px, r.py, 0.07,
                                                 0.24, 1.0f, 0.55f, 0.0f, 1.0f));
                } else if (r.trigger == "target_lost") {
                    arr.markers.push_back(sphere(stamp, "target_lost", id++, r.px, r.py, 0.06,
                                                 0.20, 0.65f, 0.35f, 0.95f, 1.0f));
                } else if (r.trigger == "path_conflict") {
                    arr.markers.push_back(sphere(stamp, "path_conflict", id++, r.px, r.py, 0.06,
                                                 0.20, 0.9f, 0.85f, 0.1f, 1.0f));
                }
            }
            added_events_ = true;
        }
        events_pub_->publish(arr);
    }

    void publish_map(const rclcpp::Time& stamp) {
        nav_msgs::msg::OccupancyGrid msg;
        msg.header.frame_id = "world";
        msg.header.stamp = stamp;
        msg.info.resolution = static_cast<float>(resolution_);
        msg.info.width = static_cast<uint32_t>(km_->cols());
        msg.info.height = static_cast<uint32_t>(km_->rows());
        msg.info.origin.position.x = 0.0;
        msg.info.origin.position.y = 0.0;
        msg.info.origin.position.z = 0.0;
        msg.info.origin.orientation.w = 1.0;
        msg.data.assign(static_cast<size_t>(km_->rows()) * km_->cols(), -1);
        for (int r = 0; r < km_->rows(); ++r) {
            for (int c = 0; c < km_->cols(); ++c) {
                const auto s = km_->state(r, c);
                const int8_t v = (s == explore::FREE) ? 0 : ((s == explore::OCCUPIED) ? 100 : -1);
                msg.data[static_cast<size_t>(r) * km_->cols() + c] = v;
            }
        }
        map_pub_->publish(msg);
    }

    size_t row_index(double t_sim) const {
        size_t lo = 0, hi = rows_.size();
        while (lo + 1 < hi) {
            const size_t mid = (lo + hi) / 2;
            if (rows_[mid].t <= t_sim) lo = mid; else hi = mid;
        }
        return lo;
    }

    void tick() {
        if (rows_.empty()) return;
        const auto now_wall = std::chrono::steady_clock::now();
        const double T_end = rows_.back().t;
        double t_sim = std::chrono::duration<double>(now_wall - t_wall_start_).count() * speed_;
        if (end_logged_) {
            // Hold the final state for 2 s (wall), then loop if requested.
            if (loop_ &&
                std::chrono::duration<double>(now_wall - end_wall_time_).count() > 2.0) {
                t_wall_start_ = now_wall;
                scan_applied_ = 0;
                km_ = std::make_unique<explore::KnownMap>(width_, height_, resolution_,
                                                          inflate_radius_);
                end_logged_ = false;
                t_sim = 0.0;
            } else {
                t_sim = T_end;
            }
        } else if (t_sim >= T_end) {
            t_sim = T_end;
        }

        // Apply logged replan-time scans whose time has come (order preserved).
        while (scan_applied_ < scan_rows_.size() &&
               rows_[scan_rows_[scan_applied_]].t <= t_sim + 1e-9) {
            const Row& r = rows_[scan_rows_[scan_applied_]];
            sim_->scan(r.px, r.py, *km_);
            km_->refresh_planning();
            ++scan_applied_;
        }

        if (!end_logged_ && t_sim >= T_end - 1e-9) {
            RCLCPP_INFO(get_logger(),
                        "replay reached end t=%.2f s: known_free=%ld known_occupied=%ld "
                        "(scan replay, planner interface only)",
                        T_end, km_->count(explore::FREE), km_->count(explore::OCCUPIED));
            end_logged_ = true;
            end_wall_time_ = now_wall;
        }

        // Current state: interpolate actual pose between log rows (20 Hz log).
        const size_t i = row_index(t_sim);
        const size_t j = std::min(i + 1, rows_.size() - 1);
        double u = 0.0;
        if (j > i && rows_[j].t > rows_[i].t) {
            u = std::clamp((t_sim - rows_[i].t) / (rows_[j].t - rows_[i].t), 0.0, 1.0);
        }
        const double px = lerp(rows_[i].px, rows_[j].px, u);
        const double py = lerp(rows_[i].py, rows_[j].py, u);
        const double vx = lerp(rows_[i].vx, rows_[j].vx, u);
        const double vy = lerp(rows_[i].vy, rows_[j].vy, u);
        const double refx = lerp(rows_[i].refx, rows_[j].refx, u);
        const double refy = lerp(rows_[i].refy, rows_[j].refy, u);
        const Row& cur = rows_[i];

        const rclcpp::Time stamp = now();

        publish_map(stamp);

        // Robot + MPC reference markers.
        visualization_msgs::msg::MarkerArray arr;
        arr.markers.push_back(sphere(stamp, "robot", 0, px, py, 0.09, 0.26, 0.1f, 0.85f, 1.0f, 1.0f));
        {
            visualization_msgs::msg::Marker arrow;
            arrow.header.frame_id = "world";
            arrow.header.stamp = stamp;
            arrow.ns = "heading";
            arrow.id = 1;
            arrow.type = visualization_msgs::msg::Marker::ARROW;
            arrow.action = visualization_msgs::msg::Marker::ADD;
            arrow.pose.position.x = px;
            arrow.pose.position.y = py;
            arrow.pose.position.z = 0.09;
            const double sp = std::hypot(vx, vy);
            if (sp > 0.05) heading_ = std::atan2(vy, vx);
            arrow.pose.orientation.z = std::sin(heading_ * 0.5);
            arrow.pose.orientation.w = std::cos(heading_ * 0.5);
            arrow.scale.x = 0.75;
            arrow.scale.y = 0.10;
            arrow.scale.z = 0.22;
            arrow.color.r = 1.0f;
            arrow.color.g = 1.0f;
            arrow.color.b = 1.0f;
            arrow.color.a = 1.0f;
            arr.markers.push_back(arrow);
        }
        arr.markers.push_back(
            sphere(stamp, "mpc_ref", 2, refx, refy, 0.07, 0.17, 1.0f, 0.55f, 0.0f, 0.95f));
        robot_pub_->publish(arr);

        // Status text (above the map, world coordinates; anchored at its centre).
        std::ostringstream ss;
        ss.setf(std::ios::fixed);
        ss.precision(2);
        ss << tag_ << " (seed=" << seed_ << ", density=" << density_ << ")   replay x"
           << speed_ << "\n"
           << "t = " << t_sim << " / " << T_end << " s   cov = " << cur.coverage
           << " (aux " << cur.coverage_aux << ")\n"
           << "speed = " << std::hypot(vx, vy) << " m/s   target L = " << cur.target_L
           << " m\n"
           << "trigger = " << (cur.trigger.empty() ? "-" : cur.trigger)
           << "   s_rem = " << cur.s_rem << "   clearance = " << cur.clearance;
        status_pub_->publish(
            text(stamp, "status", 200, 6.0, 10.9, 0.5, 0.38, ss.str(), 1.0f, 1.0f, 1.0f));
    }

    std::string run_dir_;
    std::string tag_;
    double speed_ = 2.0;
    bool loop_ = true;

    int seed_ = 1;
    double density_ = 0.12;
    double width_ = 20.0, height_ = 10.0, resolution_ = 0.2, inflate_radius_ = 0.4;
    explore::SensorConfig sensor_cfg_;

    std::vector<Row> rows_;
    std::vector<size_t> scan_rows_;
    size_t scan_applied_ = 0;

    std::unique_ptr<explore::Simulator> sim_;
    std::unique_ptr<explore::KnownMap> km_;

    rclcpp::Publisher<nav_msgs::msg::OccupancyGrid>::SharedPtr map_pub_;
    rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr path_pub_;
    rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr events_pub_;
    rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr robot_pub_;
    rclcpp::Publisher<visualization_msgs::msg::Marker>::SharedPtr status_pub_;
    rclcpp::TimerBase::SharedPtr timer_;
    std::chrono::steady_clock::time_point t_wall_start_;
    std::chrono::steady_clock::time_point end_wall_time_;
    bool added_events_ = false;
    bool end_logged_ = false;
    double heading_ = 0.0;
};

int main(int argc, char** argv) {
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<E3ReplayNode>());
    rclcpp::shutdown();
    return 0;
}
