// E5 snapshot figures (task_spec section 7): renders vector SVG snapshots of
// one saved MINCO+MPC run (e.g. out/runs/e3_seed1). Each figure shows, at a
// logged instant: known map (unknown / free / occupied colours), truth
// obstacle outline (evaluation-only Simulator::truth_obstacle_outline),
// frontier clusters, selected target, global A* path, local MINCO trajectory,
// executed trajectory so far, robot position and sensing circle.
//
// Inputs
//   --run   <run dir>   config.json + log.csv (actual trajectory, params)
//   --snaps <snap dir>  snap_<k>.txt written by run_exploration when
//                       E5_SNAP_DIR / E5_SNAP_TIMES were set (planning state)
//   --out   <fig dir>   output directory (default out/figs)
//   --prefix <name>     output file prefix (default e5_snapshot_<tag>)
// Own work (E5). Truth is obtained only through Simulator's evaluation-only
// outline method; the planner is not involved in figure generation.
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <sstream>
#include <string>
#include <utility>
#include <vector>

#include "explore_core/simulator.hpp"

namespace fs = std::filesystem;

namespace {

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

std::vector<std::string> split_ws(const std::string& line) {
    std::vector<std::string> out;
    std::stringstream ss(line);
    std::string item;
    while (ss >> item) out.push_back(item);
    return out;
}

std::vector<std::string> split_csv(const std::string& line) {
    std::vector<std::string> out;
    std::stringstream ss(line);
    std::string item;
    while (std::getline(ss, item, ',')) out.push_back(item);
    return out;
}

struct Cluster {
    int id = -1;
    int size = 0;
    double rep_x = 0.0, rep_y = 0.0;
    double cx = 0.0, cy = 0.0;
    std::vector<std::pair<double, double>> cells;
};

struct Snap {
    int index = 0;
    double requested_t = 0.0;
    double t = 0.0;
    double px = 0.0, py = 0.0;
    double vx = 0.0, vy = 0.0;
    double cov = 0.0, cov_aux = 0.0;
    int target_cluster = -1;
    double target_L = 0.0;
    int rep_r = -1, rep_c = -1;
    int map_rows = 0, map_cols = 0;
    double res = 0.2;
    std::vector<std::string> grid;
    std::vector<std::pair<double, double>> path;
    double t_rel = 0.0, traj_T = 0.0;
    std::vector<std::pair<double, double>> traj;
    std::vector<Cluster> clusters;
};

bool parse_snap(const std::string& path, Snap& s) {
    std::ifstream f(path);
    if (!f) return false;
    std::string line;
    Cluster* cur = nullptr;
    while (std::getline(f, line)) {
        if (line.empty()) continue;
        const auto tok = split_ws(line);
        if (tok.empty()) continue;
        const std::string& k = tok[0];
        if (k == "snap_index" && tok.size() >= 2) s.index = std::stoi(tok[1]);
        else if (k == "requested_t" && tok.size() >= 2) s.requested_t = std::stod(tok[1]);
        else if (k == "t" && tok.size() >= 2) s.t = std::stod(tok[1]);
        else if (k == "pos" && tok.size() >= 3) { s.px = std::stod(tok[1]); s.py = std::stod(tok[2]); }
        else if (k == "vel" && tok.size() >= 3) { s.vx = std::stod(tok[1]); s.vy = std::stod(tok[2]); }
        else if (k == "cov" && tok.size() >= 3) { s.cov = std::stod(tok[1]); s.cov_aux = std::stod(tok[2]); }
        else if (k == "target_cluster" && tok.size() >= 2) s.target_cluster = std::stoi(tok[1]);
        else if (k == "target_L" && tok.size() >= 2) s.target_L = std::stod(tok[1]);
        else if (k == "target_rep_cell" && tok.size() >= 3) {
            s.rep_r = std::stoi(tok[1]); s.rep_c = std::stoi(tok[2]);
        } else if (k == "map" && tok.size() >= 4) {
            s.map_rows = std::stoi(tok[1]); s.map_cols = std::stoi(tok[2]); s.res = std::stod(tok[3]);
            s.grid.clear();
            for (int r = 0; r < s.map_rows; ++r) {
                std::string row;
                std::getline(f, row);
                if (!row.empty() && row.back() == '\r') row.pop_back();
                s.grid.push_back(row);
            }
        } else if (k == "npath" && tok.size() >= 2) {
            const int n = std::stoi(tok[1]);
            for (int i = 0; i < n; ++i) {
                if (!std::getline(f, line)) break;
                const auto t2 = split_ws(line);
                if (t2.size() >= 3 && t2[0] == "path") {
                    s.path.emplace_back(std::stod(t2[1]), std::stod(t2[2]));
                }
            }
        } else if (k == "traj" && tok.size() >= 4) {
            s.t_rel = std::stod(tok[1]); s.traj_T = std::stod(tok[2]);
            const int n = std::stoi(tok[3]);
            for (int i = 0; i < n; ++i) {
                if (!std::getline(f, line)) break;
                const auto t2 = split_ws(line);
                if (t2.size() >= 3 && t2[0] == "traj_pt") {
                    s.traj.emplace_back(std::stod(t2[1]), std::stod(t2[2]));
                }
            }
        } else if (k == "nclusters" && tok.size() >= 2) {
            s.clusters.clear();
        } else if (k == "cluster" && tok.size() >= 7) {
            Cluster c;
            c.id = std::stoi(tok[1]); c.size = std::stoi(tok[2]);
            c.rep_x = std::stod(tok[3]); c.rep_y = std::stod(tok[4]);
            c.cx = std::stod(tok[5]); c.cy = std::stod(tok[6]);
            s.clusters.push_back(c);
            cur = &s.clusters.back();
        } else if (k == "cell" && tok.size() >= 3 && cur != nullptr) {
            cur->cells.emplace_back(std::stod(tok[1]), std::stod(tok[2]));
        }
    }
    return s.map_rows > 0 && s.map_cols > 0;
}

struct LogRow {
    double t = 0.0, px = 0.0, py = 0.0;
};

std::vector<LogRow> read_log_positions(const std::string& path) {
    std::vector<LogRow> rows;
    std::ifstream f(path);
    if (!f) return rows;
    std::string line;
    std::getline(f, line);
    while (std::getline(f, line)) {
        if (line.empty()) continue;
        const auto c = split_csv(line);
        if (c.size() < 3) continue;
        rows.push_back({std::stod(c[0]), std::stod(c[1]), std::stod(c[2])});
    }
    return rows;
}

std::string fmt(double v, int prec) {
    std::ostringstream os;
    os << std::fixed << std::setprecision(prec) << v;
    return os.str();
}

void star_svg(std::ostream& f, double cx, double cy, double r_out, double r_in, int n,
              const char* fill) {
    f << "<polygon points=\"";
    for (int i = 0; i < 2 * n; ++i) {
        const double ang = -M_PI / 2.0 + i * M_PI / n;
        const double r = (i % 2 == 0) ? r_out : r_in;
        f << (i ? " " : "") << fmt(cx + r * std::cos(ang), 2) << ","
          << fmt(cy + r * std::sin(ang), 2);
    }
    f << "\" fill=\"" << fill << "\" stroke=\"#000000\" stroke-width=\"0.8\"/>\n";
}

}  // namespace

int main(int argc, char** argv) {
    std::string run_dir = "out/runs/e3_seed1";
    std::string snaps_dir;
    std::string out_dir = "out/figs";
    std::string prefix;
    for (int i = 1; i + 1 < argc; ++i) {
        const std::string a = argv[i];
        if (a == "--run") run_dir = argv[++i];
        else if (a == "--snaps") snaps_dir = argv[++i];
        else if (a == "--out") out_dir = argv[++i];
        else if (a == "--prefix") prefix = argv[++i];
    }
    if (snaps_dir.empty()) snaps_dir = run_dir + "_snaps";
    if (prefix.empty()) {
        std::string tag = run_dir;
        while (tag.size() > 1 && tag.back() == '/') tag.pop_back();
        const auto pos = tag.find_last_of('/');
        tag = (pos == std::string::npos) ? tag : tag.substr(pos + 1);
        prefix = "e5_snapshot_" + tag;
    }
    fs::create_directories(out_dir);

    // Config (seed, density, map, sensor) from the saved run.
    int seed = 1;
    double density = 0.12, width = 20.0, height = 10.0;
    double r_sense = 4.0, lambda = 0.5, v_max = 2.0;
    int num_rays = 360;
    {
        std::ifstream f(run_dir + "/config.json");
        std::stringstream ss;
        ss << f.rdbuf();
        const std::string cfg = ss.str();
        seed = static_cast<int>(json_number(cfg, "seed", 1.0));
        density = json_number(cfg, "density", 0.12);
        width = json_number(cfg, "width", 20.0);
        height = json_number(cfg, "height", 10.0);
        r_sense = json_number(cfg, "range", 4.0);
        num_rays = static_cast<int>(json_number(cfg, "num_rays", 360.0));
        lambda = json_number(cfg, "lambda", 0.5);
        v_max = json_number(cfg, "v_max", 2.0);
    }
    explore::SensorConfig sensor;
    sensor.range = r_sense;
    sensor.num_rays = num_rays;
    explore::Simulator sim(seed, density, sensor);
    const auto truth_edges = sim.truth_obstacle_outline();
    const auto log_rows = read_log_positions(run_dir + "/log.csv");

    // Collect snapshot files.
    std::vector<std::string> snap_files;
    for (const auto& e : fs::directory_iterator(snaps_dir)) {
        if (e.is_regular_file() && e.path().filename().string().rfind("snap_", 0) == 0 &&
            e.path().extension() == ".txt") {
            snap_files.push_back(e.path().string());
        }
    }
    std::sort(snap_files.begin(), snap_files.end());
    if (snap_files.empty()) {
        std::cerr << "no snap_*.txt in " << snaps_dir << "\n";
        return 1;
    }

    // Layout (20x10 m map at 50 px/m).
    const double S = 50.0, ML = 70.0, MT = 56.0, MR = 30.0, MB = 170.0;
    const double mapW = width * S, mapH = height * S;
    const double W = ML + mapW + MR, H = MT + mapH + MB;
    auto X = [&](double wx) { return ML + wx * S; };
    auto Y = [&](double wy) { return MT + (height - wy) * S; };

    int n_written = 0;
    for (const auto& sf : snap_files) {
        Snap sp;
        if (!parse_snap(sf, sp)) {
            std::cerr << "failed to parse " << sf << "\n";
            continue;
        }
        const std::string outp =
            out_dir + "/" + prefix + "_t" + fmt(sp.t, 1) + ".svg";
        std::ofstream f(outp);
        if (!f) {
            std::cerr << "cannot write " << outp << "\n";
            continue;
        }
        f.setf(std::ios::fixed);
        f.precision(2);
        f << "<svg xmlns=\"http://www.w3.org/2000/svg\" width=\"" << fmt(W, 0) << "\" height=\""
          << fmt(H, 0) << "\" viewBox=\"0 0 " << fmt(W, 0) << " " << fmt(H, 0)
          << "\" font-family=\"DejaVu Sans, Arial, sans-serif\">\n";
        f << "<rect x=\"0\" y=\"0\" width=\"" << fmt(W, 0) << "\" height=\"" << fmt(H, 0)
          << "\" fill=\"#ffffff\"/>\n";
        // Title.
        f << "<text x=\"" << ML << "\" y=\"20\" font-size=\"14\" font-weight=\"bold\">"
          << prefix << "  t=" << fmt(sp.t, 2) << " s  coverage=" << fmt(sp.cov, 3)
          << "  (seed=" << seed << ", density=" << fmt(density, 2) << ")</text>\n";
        f << "<text x=\"" << ML << "\" y=\"38\" font-size=\"11\">MINCO+MPC, lambda="
          << fmt(lambda, 2) << ", R_sense=" << fmt(r_sense, 1) << " m, v_max=" << fmt(v_max, 2)
          << " m/s, T_replan=0.5 s, dt_mpc=0.05 s; target_L=" << fmt(sp.target_L, 2)
          << " m; clusters=" << sp.clusters.size()
          << " (selected id=" << sp.target_cluster << ")</text>\n";

        // 1) Known map cells as rects (runs of equal state).
        for (int r = 0; r < sp.map_rows; ++r) {
            int c = 0;
            while (c < sp.map_cols) {
                const char s = sp.grid[static_cast<size_t>(r)][static_cast<size_t>(c)];
                int c1 = c + 1;
                while (c1 < sp.map_cols &&
                       sp.grid[static_cast<size_t>(r)][static_cast<size_t>(c1)] == s) {
                    ++c1;
                }
                const char* color = (s == '0') ? "#d9d9d9" : (s == '1') ? "#ffffff" : "#262626";
                f << "<rect x=\"" << fmt(X(c * sp.res), 2) << "\" y=\""
                  << fmt(Y((r + 1) * sp.res), 2) << "\" width=\"" << fmt((c1 - c) * sp.res * S, 2)
                  << "\" height=\"" << fmt(sp.res * S, 2) << "\" fill=\"" << color << "\"/>\n";
                c = c1;
            }
        }
        // 2) Truth obstacle outline (red).
        f << "<g stroke=\"#d62728\" stroke-width=\"1.3\" fill=\"none\">\n";
        for (const auto& e : truth_edges) {
            f << "<line x1=\"" << X(e[0]) << "\" y1=\"" << Y(e[1]) << "\" x2=\"" << X(e[2])
              << "\" y2=\"" << Y(e[3]) << "\"/>\n";
        }
        f << "</g>\n";
        // 3) Frontier clusters (cyan; selected target cluster green) + reps.
        for (const auto& cl : sp.clusters) {
            const bool sel = (cl.id == sp.target_cluster);
            const char* col = sel ? "#2ca02c" : "#17becf";
            for (const auto& c : cl.cells) {
                f << "<rect x=\"" << fmt(X(c.first) - 3.0, 2) << "\" y=\""
                  << fmt(Y(c.second) - 3.0, 2) << "\" width=\"6\" height=\"6\" fill=\"" << col
                  << "\" fill-opacity=\"0.85\"/>\n";
            }
            if (!sel) {
                f << "<circle cx=\"" << X(cl.rep_x) << "\" cy=\"" << Y(cl.rep_y)
                  << "\" r=\"2.5\" fill=\"#17becf\" stroke=\"#000000\" stroke-width=\"0.6\"/>\n";
            }
        }
        for (const auto& cl : sp.clusters) {
            if (cl.id == sp.target_cluster) {
                star_svg(f, X(cl.rep_x), Y(cl.rep_y), 9.0, 4.0, 5, "#2ca02c");
            }
        }
        // 4) Global A* path (orange dashed).
        if (!sp.path.empty()) {
            f << "<polyline fill=\"none\" stroke=\"#ff7f0e\" stroke-width=\"2\" "
                 "stroke-dasharray=\"7,4\" points=\"";
            for (const auto& q : sp.path) f << X(q.first) << "," << Y(q.second) << " ";
            f << "\"/>\n";
        }
        // 5) Local MINCO trajectory (purple).
        if (sp.traj.size() >= 2) {
            f << "<polyline fill=\"none\" stroke=\"#9467bd\" stroke-width=\"2.6\" points=\"";
            for (const auto& q : sp.traj) f << X(q.first) << "," << Y(q.second) << " ";
            f << "\"/>\n";
        }
        // 6) Executed trajectory so far (blue).
        {
            std::vector<std::pair<double, double>> ex;
            for (const auto& r : log_rows) {
                if (r.t <= sp.t + 1e-9) ex.emplace_back(r.px, r.py);
                else break;
            }
            ex.emplace_back(sp.px, sp.py);
            if (ex.size() >= 2) {
                f << "<polyline fill=\"none\" stroke=\"#1f77b4\" stroke-width=\"1.8\" points=\"";
                for (const auto& q : ex) f << X(q.first) << "," << Y(q.second) << " ";
                f << "\"/>\n";
            }
            if (!log_rows.empty()) {
                // Start marker (green square).
                f << "<rect x=\"" << fmt(X(log_rows.front().px) - 4.0, 2) << "\" y=\""
                  << fmt(Y(log_rows.front().py) - 4.0, 2)
                  << "\" width=\"8\" height=\"8\" fill=\"#2ca02c\" stroke=\"#000000\"/>\n";
            }
        }
        // 7) Sensing circle + robot position.
        f << "<circle cx=\"" << X(sp.px) << "\" cy=\"" << Y(sp.py) << "\" r=\"" << fmt(r_sense * S, 2)
          << "\" fill=\"none\" stroke=\"#1f77b4\" stroke-width=\"1\" stroke-dasharray=\"4,3\" "
             "stroke-opacity=\"0.75\"/>\n";
        f << "<circle cx=\"" << X(sp.px) << "\" cy=\"" << Y(sp.py)
          << "\" r=\"5\" fill=\"#000000\" stroke=\"#ffffff\" stroke-width=\"1.5\"/>\n";
        // 8) Map border + axes.
        f << "<rect x=\"" << ML << "\" y=\"" << MT << "\" width=\"" << mapW << "\" height=\""
          << mapH << "\" fill=\"none\" stroke=\"#000000\"/>\n";
        for (double x = 0.0; x <= width + 1e-9; x += 2.0) {
            f << "<line x1=\"" << X(x) << "\" y1=\"" << MT + mapH << "\" x2=\"" << X(x)
              << "\" y2=\"" << MT + mapH + 4 << "\" stroke=\"#000000\"/>\n";
            f << "<text x=\"" << X(x) << "\" y=\"" << MT + mapH + 16
              << "\" font-size=\"10\" text-anchor=\"middle\">" << fmt(x, 0) << "</text>\n";
        }
        for (double y = 0.0; y <= height + 1e-9; y += 2.0) {
            f << "<line x1=\"" << ML - 4 << "\" y1=\"" << Y(y) << "\" x2=\"" << ML << "\" y2=\""
              << Y(y) << "\" stroke=\"#000000\"/>\n";
            f << "<text x=\"" << ML - 7 << "\" y=\"" << Y(y) + 3.5
              << "\" font-size=\"10\" text-anchor=\"end\">" << fmt(y, 0) << "</text>\n";
        }
        f << "<text x=\"" << ML + mapW / 2 << "\" y=\"" << MT + mapH + 34
          << "\" font-size=\"11\" text-anchor=\"middle\">x [m]</text>\n";
        f << "<text x=\"16\" y=\"" << MT + mapH / 2
          << "\" font-size=\"11\" text-anchor=\"middle\" transform=\"rotate(-90 16 "
          << MT + mapH / 2 << ")\">y [m]</text>\n";

        // 9) Legend (two rows below the map).
        const double ly0 = MT + mapH + 56.0, ly1 = ly0 + 34.0;
        double lx = ML;
        double ly = ly0;
        auto swatch = [&](const char* fill, const char* stroke, const char* dash) {
            f << "<rect x=\"" << lx << "\" y=\"" << ly - 10 << "\" width=\"16\" height=\"12\" "
              << "fill=\"" << fill << "\" stroke=\"" << stroke << "\"";
            if (dash && dash[0]) f << " stroke-dasharray=\"" << dash << "\"";
            f << "/>\n";
            lx += 22;
        };
        auto label = [&](const std::string& s) {
            f << "<text x=\"" << lx << "\" y=\"" << ly << "\" font-size=\"11\">" << s
              << "</text>\n";
            lx += 8.0 * s.size() + 26.0;
        };
        swatch("#d9d9d9", "#999999", "");
        label("unknown");
        swatch("#ffffff", "#999999", "");
        label("free");
        swatch("#262626", "#262626", "");
        label("occupied (known)");
        swatch("none", "#d62728", "");
        label("truth obstacle outline");
        swatch("#17becf", "#17becf", "");
        label("frontier cells");

        lx = ML;
        ly += 30.0;
        swatch("#2ca02c", "#2ca02c", "");
        label("selected target cluster (star = rep)");
        swatch("none", "#ff7f0e", "7,4");
        label("global A* path");
        swatch("none", "#9467bd", "");
        label("local MINCO trajectory");

        lx = ML;
        ly += 30.0;
        swatch("none", "#1f77b4", "");
        label("executed trajectory");
        swatch("#000000", "#000000", "");
        label("robot");
        swatch("none", "#1f77b4", "4,3");
        label("sensing circle (R_sense=" + fmt(r_sense, 1) + " m)");
        f << "</svg>\n";
        ++n_written;
        std::cout << "wrote " << outp << " (t=" << fmt(sp.t, 2) << " s, clusters="
                  << sp.clusters.size() << ", path_pts=" << sp.path.size()
                  << ", traj_pts=" << sp.traj.size() << ")\n";
        (void)ly1;
    }
    return n_written > 0 ? 0 : 1;
}
