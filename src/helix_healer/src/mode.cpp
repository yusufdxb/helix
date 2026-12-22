#include "helix_healer/mode.hpp"

#include <fcntl.h>
#include <sys/stat.h>
#include <unistd.h>

#include <algorithm>
#include <cerrno>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <stdexcept>

namespace helix_healer {

namespace {

std::string join(const std::vector<std::string>& v) {
  std::string o;
  for (const auto& x : v) o += (o.empty() ? "" : ",") + x;
  return o;
}

bool add(std::vector<std::string>& v, const std::string& x) {
  if (std::find(v.begin(), v.end(), x) != v.end()) return false;
  v.push_back(x);
  return true;
}

// Appends one line and syncs it, creating the file. Returns "" or the error.
std::string append(const std::string& path, const std::string& line) {
  const int fd = ::open(path.c_str(), O_WRONLY | O_CREAT | O_APPEND | O_CLOEXEC, 0644);
  if (fd < 0) return std::strerror(errno);
  std::string err;
  if (::write(fd, line.data(), line.size()) != static_cast<ssize_t>(line.size()) || ::fsync(fd) != 0)
    err = std::strerror(errno);
  ::close(fd);
  // The new directory entry must survive a power loss too.
  const auto dir = std::filesystem::path(path).parent_path();
  if (const int d = ::open(dir.empty() ? "." : dir.c_str(), O_RDONLY | O_DIRECTORY | O_CLOEXEC); d >= 0) {
    ::fsync(d);
    ::close(d);
  }
  return err;
}

}  // namespace

Mode::Mode(bool observe, std::string latch_file) : observe_(observe), file_(std::move(latch_file)) {
  if (file_.empty() || observe_) return;
  auto refuse = [&](const std::string& why) { throw std::runtime_error("stop_latch_file '" + file_ + "': " + why); };
  struct stat st {};
  if (::stat(file_.c_str(), &st) == 0) {
    if (!S_ISREG(st.st_mode)) refuse("not a regular file");
    stopped_ = true;
    std::ifstream in(file_);
    for (std::string l; std::getline(in, l);)
      if (!l.empty()) add(stops_, l);
    if (stops_.empty()) stops_.push_back("unknown");
    return;
  }
  if (errno != ENOENT) refuse(std::strerror(errno));
  // Find out now, not at the first stop, that the latch cannot be written.
  std::error_code ec;
  const auto dir = std::filesystem::path(file_).parent_path();
  if (!dir.empty()) std::filesystem::create_directories(dir, ec);
  const std::string probe = file_ + ".probe";
  if (const auto err = append(probe, "x"); !err.empty()) refuse(err);
  ::unlink(probe.c_str());
}

std::string Mode::stop(const std::string& what) {
  std::lock_guard lk(mu_);
  if (observe_) return "";
  stopped_ = true;
  if (!add(stops_, what) || file_.empty()) return "";
  return append(file_, what + "\n");
}

void Mode::degraded(const std::string& what) {
  std::lock_guard lk(mu_);
  add(degraded_, what);
}

void Mode::ready() {
  std::lock_guard lk(mu_);
  ready_ = true;
}

void Mode::lost() {
  std::lock_guard lk(mu_);
  ready_ = false;
}

void Mode::waiting(std::string who) {
  std::lock_guard lk(mu_);
  waiting_ = std::move(who);
}

std::string Mode::text() const {
  std::lock_guard lk(mu_);
  if (observe_) return "OBSERVE";
  if (stopped_) return "SAFE_STOP " + join(stops_);
  if (!ready_) return "STARTING" + (waiting_.empty() ? "" : " waiting for " + waiting_);
  return degraded_.empty() ? "OK" : "DEGRADED " + join(degraded_);
}

bool Mode::stopped() const {
  std::lock_guard lk(mu_);
  return stopped_;
}

bool Mode::starting() const {
  std::lock_guard lk(mu_);
  return !observe_ && !stopped_ && !ready_;
}

bool Mode::stop_asserted() const {
  std::lock_guard lk(mu_);
  return stopped_ || !ready_;
}

double PauseClock::now(double raw) {
  std::lock_guard lk(mu_);
  if (raw - last_ > max_gap_) paused_ += raw - last_;
  last_ = std::max(last_, raw);
  return last_ - paused_;
}

void PauseClock::set_max_gap(double s) {
  std::lock_guard lk(mu_);
  max_gap_ = s;
}

double PauseClock::paused() const {
  std::lock_guard lk(mu_);
  return paused_;
}

}  // namespace helix_healer
