#include "helix_monitor/config.hpp"

#include <cmath>
#include <fstream>
#include <map>
#include <set>
#include <sstream>
#include <stdexcept>

namespace helix_monitor {
namespace {

using Kv = std::map<std::string, std::string>;

// Every number must be finite: comparisons with NaN are false and an infinite limit is never
// reached, so either would switch a check off, or make the stop verifier say VERIFIED, in silence.
double number(const std::string& s) {
  std::size_t used = 0;
  double v = 0.0;
  try {
    v = std::stod(s, &used);
  } catch (const std::logic_error&) {
    used = 0;
  }
  if (used == 0 || used != s.size() || !std::isfinite(v)) throw std::runtime_error("bad number '" + s + "'");
  return v;
}

std::vector<double> nums(const std::string& s) {
  std::vector<double> out;
  std::stringstream ss(s);
  std::string tok;
  while (std::getline(ss, tok, ',')) out.push_back(number(tok));
  return out;
}

struct Line {
  int no;
  Kv kv;
  double num(const std::string& k, double def) const {
    auto it = kv.find(k);
    return it == kv.end() ? def : number(it->second);
  }
  // Value of k, which must lie in [lo, hi].
  double num(const std::string& k, double def, double lo, double hi) const {
    const double v = num(k, def);
    if (v < lo || v > hi) throw std::runtime_error(k + " is out of range");
    return v;
  }
  bool flag(const std::string& k, bool def) const {
    const double v = num(k, def);
    if (v != 0 && v != 1) throw std::runtime_error(k + " must be 0 or 1");
    return v != 0;
  }
  void only(const std::set<std::string>& keys) const {
    for (const auto& [k, v] : kv)
      if (!keys.count(k)) throw std::runtime_error("unknown key '" + k + "'");
  }
  std::vector<double> list(const std::string& k, std::size_t n = 0) const {
    auto it = kv.find(k);
    if (it == kv.end()) throw std::runtime_error("line " + std::to_string(no) + ": missing " + k);
    auto v = nums(it->second);
    if (n && v.size() != n)
      throw std::runtime_error("line " + std::to_string(no) + ": " + k + " needs " + std::to_string(n) + " values");
    return v;
  }
  std::vector<std::size_t> idx(const std::string& k, std::size_t n = 0) const {
    std::vector<std::size_t> out;
    for (double d : list(k, n)) {
      if (d < 0 || d > 1000 || d != std::floor(d)) throw std::runtime_error(k + " holds a bad channel index");
      out.push_back(static_cast<std::size_t>(d));
    }
    return out;
  }
};

template <std::size_t N, typename T>
std::array<T, N> arr(const std::vector<T>& v) {
  std::array<T, N> a{};
  for (std::size_t i = 0; i < N; ++i) a[i] = v[i];
  return a;
}

}  // namespace

std::unique_ptr<Config> parse_config(const std::string& text) {
  auto cfg = std::make_unique<Config>();
  std::stringstream in(text);
  std::string raw;
  int no = 0;
  while (std::getline(in, raw)) {
    ++no;
    if (auto h = raw.find('#'); h != std::string::npos) raw.resize(h);
    std::stringstream ls(raw);
    std::vector<std::string> pos;
    Line L{no, {}};
    std::string tok;
    while (ls >> tok) {
      if (auto eq = tok.find('='); eq != std::string::npos) L.kv[tok.substr(0, eq)] = tok.substr(eq + 1);
      else pos.push_back(tok);
    }
    if (pos.empty()) continue;
    const std::string& kind = pos[0];
    auto need = [&](std::size_t n) {
      if (pos.size() < n) throw std::runtime_error("line " + std::to_string(no) + ": " + kind + " needs a stream name");
    };
    try {
      constexpr double kMax = 1e9;     // the offline studies use 1e9 for "never"; it is explicit, unlike inf
      constexpr double kTiny = 1e-6;
      if (kind == "rate") {
        need(2);
        L.only({"window_s", "min_hz", "max_hz", "timeout_s", "clear_s"});
        const RateCheck::Params p{L.num("window_s", 1.0, kTiny, kMax), L.num("min_hz", 0.0, 0, kMax), L.num("max_hz", 1e9, kTiny, kMax),
                                  L.num("timeout_s", 0.5, kTiny, kMax), L.num("clear_s", 0.5, 0, kMax)};
        if (p.min_hz >= p.max_hz) throw std::runtime_error("min_hz must be below max_hz");
        cfg->monitor.add(std::make_unique<RateCheck>(pos[1], p));
      } else if (kind == "frozen") {
        need(2);
        L.only({"frozen_s", "min_count"});
        cfg->monitor.add(std::make_unique<FrozenCheck>(
            pos[1], FrozenCheck::Params{L.num("frozen_s", 0.2, kTiny, kMax), static_cast<std::size_t>(L.num("min_count", 3, 2, kMax))}));
      } else if (kind == "stamp") {
        need(2);
        L.only({"stall_s"});
        cfg->monitor.add(std::make_unique<StampCheck>(pos[1], StampCheck::Params{L.num("stall_s", 0.2, kTiny, kMax)}));
      } else if (kind == "range") {
        need(2);
        L.only({"ch", "lo", "hi", "hold_s", "clear_s"});
        RangeCheck::Params p;
        p.channels = L.idx("ch");
        if (p.channels.empty()) throw std::runtime_error("ch is empty");
        p.lo = L.list("lo", p.channels.size());
        p.hi = L.list("hi", p.channels.size());
        for (std::size_t i = 0; i < p.lo.size(); ++i)
          if (p.lo[i] > p.hi[i]) throw std::runtime_error("lo is above hi");
        p.hold_s = L.num("hold_s", 0.0, 0, kMax);
        p.clear_s = L.num("clear_s", 0.5, 0, kMax);
        cfg->monitor.add(std::make_unique<RangeCheck>(pos[1], p));
      } else if (kind == "residual") {
        need(3);
        L.only({"a_ch", "b_ch", "R", "d", "tau_s", "threshold", "hold_s", "clear_s", "stale_s"});
        ResidualCheck::Params p;
        p.a_channels = arr<3>(L.idx("a_ch", 3));
        p.b_channels = arr<3>(L.idx("b_ch", 3));
        if (L.kv.count("R")) p.R = arr<9>(L.list("R", 9));
        if (L.kv.count("d")) p.d = arr<3>(L.list("d", 3));
        p.tau_s = L.num("tau_s", p.tau_s, kTiny, kMax);
        p.threshold = L.num("threshold", p.threshold, 0, kMax);
        p.hold_s = L.num("hold_s", p.hold_s, 0, kMax);
        p.clear_s = L.num("clear_s", p.clear_s, 0, kMax);
        p.stale_s = L.num("stale_s", p.stale_s, kTiny, kMax);
        cfg->monitor.add(std::make_unique<ResidualCheck>(pos[1], pos[2], p));
      } else if (kind == "group") {
        need(3);
        L.only({"ch", "scale", "raw", "max", "detrend", "quiet", "moving"});
        EvidenceGroup g;
        g.name = pos[1];
        g.stream = pos[2];
        g.channels = L.idx("ch");
        if (g.channels.empty()) throw std::runtime_error("ch is empty");
        g.scale = L.kv.count("scale") ? L.list("scale", g.channels.size()) : std::vector<double>(g.channels.size(), 1.0);
        for (double x : g.scale)
          if (x == 0) throw std::runtime_error("a zero scale hides motion on that channel");
        g.raw = L.flag("raw", true);
        g.use_max = L.flag("max", false);
        g.detrend = L.flag("detrend", false);
        g.quiet = L.num("quiet", 1.0, 1e-9, kMax);
        g.moving = L.num("moving", 3.0, 1e-9, kMax);
        if (g.moving < g.quiet) throw std::runtime_error("moving is below quiet");
        cfg->groups.push_back(g);
      } else if (kind == "stop") {
        L.only({"window_s", "deadline_s", "stale_s", "min_groups", "require_raw"});
        if (cfg->has_stop) throw std::runtime_error("second stop line");
        cfg->has_stop = true;
        cfg->stop = {L.num("window_s", 0.5, 0.01, 60), L.num("deadline_s", 2.0, 0.01, 600), L.num("stale_s", 0.2, 0.001, 60),
                     static_cast<int>(L.num("min_groups", 2, 1, 100)), L.flag("require_raw", true)};
        if (cfg->stop.deadline_s < cfg->stop.window_s) throw std::runtime_error("deadline_s is below window_s");
      } else {
        throw std::runtime_error("unknown directive '" + kind + "'");
      }
    } catch (const std::runtime_error& e) {
      const std::string m = e.what();
      throw std::runtime_error(m.rfind("line ", 0) == 0 ? m : "line " + std::to_string(no) + ": " + m);
    }
  }
  return cfg;
}

std::unique_ptr<Config> load_config(const std::string& path) {
  std::ifstream f(path);
  if (!f) throw std::runtime_error("cannot open " + path);
  std::stringstream ss;
  ss << f.rdbuf();
  return parse_config(ss.str());
}

}  // namespace helix_monitor
