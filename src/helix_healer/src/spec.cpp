#include "helix_healer/spec.hpp"

#include <algorithm>
#include <cmath>
#include <fstream>
#include <map>
#include <sstream>
#include <stdexcept>

namespace helix_healer {

const NodeSpec* Spec::find(const std::string& name) const {
  for (const auto& n : nodes)
    if (n.name == name) return &n;
  return nullptr;
}

namespace {

[[noreturn]] void fail(int no, const std::string& msg) {
  throw std::runtime_error("spec line " + std::to_string(no) + ": " + msg);
}

double num(int no, const std::string& s) {
  try {
    std::size_t used = 0;
    double v = std::stod(s, &used);
    if (used != s.size()) fail(no, "bad number '" + s + "'");
    if (!std::isfinite(v)) fail(no, "'" + s + "' is not a finite number");
    return v;
  } catch (const std::logic_error&) {
    fail(no, "bad number '" + s + "'");
  }
}

double ranged(int no, const std::string& key, const std::string& s, double lo, double hi) {
  const double v = num(no, s);
  if (v < lo || v > hi) {
    std::ostringstream m;
    m << key << '=' << s << " is outside [" << lo << ", " << hi << "]";
    fail(no, m.str());
  }
  return v;
}

int count(int no, const std::string& key, const std::string& s) {
  const double v = ranged(no, key, s, 1, 1000);
  if (v != std::floor(v)) fail(no, key + "=" + s + " must be a whole number");
  return static_cast<int>(v);
}

void set_param(HealerParams& p, int no, const std::string& k, const std::string& v) {
  struct Range { double* p; double lo, hi; };
  const std::map<std::string, Range> d = {
      {"tick_hz", {&p.tick_hz, 5, 1000}},
      {"stale_periods", {&p.stale_periods, 1, 1000}},
      {"stale_min_s", {&p.stale_min_s, 0.001, 60}},
      {"degraded_ratio", {&p.degraded_ratio, 0.01, 0.99}},
      {"rate_window_s", {&p.rate_window_s, 0.05, 600}},
      {"confirm_s", {&p.confirm_s, 0, 60}},
      {"verify_s", {&p.verify_s, 0.05, 600}},
      {"startup_grace_s", {&p.startup_grace_s, 0, 600}},
      {"backoff_s", {&p.backoff_s, 0, 600}},
      {"backoff_max_s", {&p.backoff_max_s, 0, 600}},
      {"window_s", {&p.window_s, 1, 86400}},
      {"loop_s", {&p.loop_s, 0, 600}},
      {"cpu_sustain_s", {&p.cpu_sustain_s, 0, 600}},
      {"leak_horizon_s", {&p.leak_horizon_s, 0, 86400}},
      {"leak_min_growth_mb", {&p.leak_min_growth_mb, 0, 1e6}},
      {"victim_grace_s", {&p.victim_grace_s, 0, 600}},
      {"common_window_s", {&p.common_window_s, 0, 60}},
      {"common_hold_s", {&p.common_hold_s, 0, 60}},
      {"lifecycle_timeout_s", {&p.lifecycle_timeout_s, 0.01, 60}},
      {"term_grace_s", {&p.term_grace_s, 0, 60}},
      {"learn_s", {&p.learn_s, 0.1, 600}},
      {"resource_period_s", {&p.resource_period_s, 0.01, 60}},
      {"fast_repair", {&p.fast_repair, 0, 1}},
      {"core_wait_s", {&p.core_wait_s, 0, 600}},
      {"adaptive", {&p.adaptive, 0, 1}},
      {"adaptive_floor_s", {&p.adaptive_floor_s, 0.001, 60}},
      {"adaptive_stale_mult", {&p.adaptive_stale_mult, 1, 1000}},
      {"adaptive_min_gaps", {&p.adaptive_min_gaps, 1, 1e6}},
      {"adaptive_min_s", {&p.adaptive_min_s, 0, 3600}},
      {"adaptive_tau_s", {&p.adaptive_tau_s, 0.1, 1e6}},
      {"adaptive_cusum_h_min", {&p.adaptive_cusum_h_min, 0.1, 1e4}},
      {"adaptive_cusum_mult", {&p.adaptive_cusum_mult, 0.1, 1000}},
      {"adaptive_confirm_s", {&p.adaptive_confirm_s, 0, 60}}};
  if (k == "max_attempts") p.max_attempts = count(no, k, v);
  else if (k == "loop_deaths") p.loop_deaths = count(no, k, v);
  else if (auto it = d.find(k); it != d.end()) *it->second.p = ranged(no, k, v, it->second.lo, it->second.hi);
  else fail(no, "unknown healer key '" + k + "'");
}

bool flag(int no, const std::string& v) {
  if (v == "1" || v == "true") return true;
  if (v == "0" || v == "false") return false;
  fail(no, "expected 0/1, got '" + v + "'");
}

void check_consistency(const Spec& spec) {
  const auto& p = spec.p;
  auto bad = [](const std::string& m) { throw std::runtime_error("spec: " + m); };
  auto str = [](double v) {
    std::ostringstream o;
    o << v;
    return o.str();
  };
  if (p.backoff_max_s < p.backoff_s) bad("backoff_max_s is below backoff_s");
  // Attempts older than window_s are forgotten. If max_attempts failed repairs cannot fit inside the
  // window, the budget never runs out and the node is restarted forever without a stop.
  if (const double need = p.max_attempts * repair_cycle_s(p); need > p.window_s)
    bad("the repair budget can never run out: max_attempts=" + std::to_string(p.max_attempts) + " failed repairs can take " +
        str(need) + " s but window_s=" + str(p.window_s) + ". Raise window_s or lower verify_s, startup_grace_s or max_attempts");
  std::map<std::string, std::string> backup_of;
  for (const auto& n : spec.nodes) {
    for (const auto& o : n.outputs)
      if (o.hz > 0 && 1.0 / o.hz > p.verify_s)
        bad("node '" + n.name + "' publishes " + o.topic + " every " + str(1.0 / o.hz) + " s, so no repair can be verified within verify_s=" + str(p.verify_s));
    if (n.fallback.empty()) continue;
    const NodeSpec& f = *spec.find(n.fallback);
    if (auto [it, fresh] = backup_of.emplace(n.fallback, n.name); !fresh)
      bad("'" + n.fallback + "' is the fallback of both '" + it->second + "' and '" + n.name + "'");
    if (n.act && !f.act) bad("fallback '" + f.name + "' is act=0, so HELIX may not start it");
    if (n.critical && !f.critical)
      bad("'" + n.name + "' is critical but its fallback '" + f.name + "' is critical=0, so losing both would not request a stop");
    std::size_t hops = 0;
    for (const NodeSpec* c = &n; !c->fallback.empty(); c = spec.find(c->fallback))
      if (++hops > spec.nodes.size()) bad("the fallback chain of '" + n.name + "' is a loop");
  }
  for (const auto& c : spec.commands)
    for (const auto& n : spec.nodes)
      for (const auto& o : n.outputs)
        if (o.topic == c.topic && !c.allows(n.ros_node.empty() ? "/" + n.name : n.ros_node))
          bad("node '" + n.name + "' publishes command topic " + c.topic + " but is not one of its owners");
}

}  // namespace

bool CommandSpec::allows(const std::string& fqn) const {
  const std::string base = fqn.substr(fqn.rfind('/') + 1);
  return std::any_of(owners.begin(), owners.end(),
                     [&](const std::string& o) { return o.find('/') == std::string::npos ? o == base : o == fqn; });
}

double repair_cycle_s(const HealerParams& p) {
  return p.confirm_s + p.term_grace_s + p.backoff_max_s + std::max(2.0, p.lifecycle_timeout_s) +
         std::max(p.verify_s, p.startup_grace_s);
}

Spec parse_spec(const std::string& text) {
  Spec spec;
  std::stringstream in(text);
  std::string raw;
  int no = 0;
  auto node = [&](const std::string& name) -> NodeSpec& {
    for (auto& n : spec.nodes)
      if (n.name == name) return n;
    fail(no, "node '" + name + "' used before its 'node' line");
  };
  while (std::getline(in, raw)) {
    ++no;
    if (auto h = raw.find('#'); h != std::string::npos) raw.resize(h);
    std::stringstream ls(raw);
    std::vector<std::string> tok;
    for (std::string t; ls >> t;) tok.push_back(t);
    if (tok.empty()) continue;
    const std::string& kind = tok[0];
    if (kind == "healer") {
      for (std::size_t i = 1; i < tok.size(); ++i) {
        auto eq = tok[i].find('=');
        if (eq == std::string::npos) fail(no, "expected key=value, got '" + tok[i] + "'");
        set_param(spec.p, no, tok[i].substr(0, eq), tok[i].substr(eq + 1));
      }
    } else if (kind == "node") {
      if (tok.size() < 2) fail(no, "node needs a name");
      if (spec.find(tok[1])) fail(no, "duplicate node '" + tok[1] + "'");
      NodeSpec n;
      n.name = tok[1];
      for (std::size_t i = 2; i < tok.size(); ++i) {
        auto eq = tok[i].find('=');
        if (eq == std::string::npos) fail(no, "expected key=value, got '" + tok[i] + "'");
        const std::string k = tok[i].substr(0, eq), v = tok[i].substr(eq + 1);
        if (k == "restart") n.restart = flag(no, v);
        else if (k == "critical") n.critical = flag(no, v);
        else if (k == "lifecycle") n.lifecycle = flag(no, v);
        else if (k == "autostart") n.autostart = flag(no, v);
        else if (k == "act") n.act = flag(no, v);
        else if (k == "fallback") n.fallback = v;
        else if (k == "cpu_max") n.cpu_max = ranged(no, k, v, 0.001, 4096);
        else if (k == "rss_max_mb") n.rss_max_mb = ranged(no, k, v, 1, 1e7);
        else if (k == "attach") n.attach = v;
        else if (k == "ros_node") n.ros_node = v;
        else fail(no, "unknown node key '" + k + "'");
      }
      spec.nodes.push_back(std::move(n));
    } else if (kind == "out") {
      if (tok.size() < 3 || tok.size() > 4) fail(no, "out NAME TOPIC [HZ]");
      // 0 means "learn the rate". Anything else that is not a usable rate would leave the output unjudged.
      const double hz = tok.size() == 4 ? num(no, tok[3]) : 0.0;
      if (hz != 0.0 && (hz < 0.01 || hz > 1e5)) fail(no, "rate " + tok[3] + " Hz is outside [0.01, 100000] (0 = learn)");
      node(tok[1]).outputs.push_back({tok[2], hz});
    } else if (kind == "in") {
      if (tok.size() != 3) fail(no, "in NAME TOPIC");
      node(tok[1]).inputs.push_back(tok[2]);
    } else if (kind == "command") {
      if (tok.size() < 3 || tok[1][0] != '/') fail(no, "command /TOPIC OWNER [OWNER...]");
      for (const auto& c : spec.commands)
        if (c.topic == tok[1]) fail(no, "second command line for " + tok[1]);
      spec.commands.push_back({tok[1], {tok.begin() + 2, tok.end()}});
    } else if (kind == "exec") {
      if (tok.size() < 3) fail(no, "exec NAME ARGV...");
      node(tok[1]).argv.assign(tok.begin() + 2, tok.end());
    } else if (kind == "then") {
      if (tok.size() < 3) fail(no, "then NAME ARGV...");
      node(tok[1]).then.emplace_back(tok.begin() + 2, tok.end());
    } else {
      fail(no, "unknown directive '" + kind + "'");
    }
  }
  for (const auto& n : spec.nodes) {
    if (n.argv.empty() && n.attach.empty())
      throw std::runtime_error("spec: node '" + n.name + "' has no exec line and no attach= pattern");
    if (!n.fallback.empty()) {
      const NodeSpec* f = spec.find(n.fallback);
      if (!f) throw std::runtime_error("spec: node '" + n.name + "' falls back to unknown '" + n.fallback + "'");
      if (f->autostart) throw std::runtime_error("spec: fallback '" + n.fallback + "' must have autostart=0");
    }
  }
  check_consistency(spec);
  return spec;
}

Spec load_spec(const std::string& path) {
  std::ifstream f(path);
  if (!f) throw std::runtime_error("cannot open spec " + path);
  std::stringstream ss;
  ss << f.rdbuf();
  return parse_spec(ss.str());
}

}  // namespace helix_healer
