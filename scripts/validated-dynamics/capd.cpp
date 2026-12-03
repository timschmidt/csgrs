// Separate-process CAPD adapter. Exact dyadic IVPs; no sampled trajectory is a tube.
#include "capd/capdlib.h"
#include <cmath>
#include <chrono>
#include <charconv>
#include <string_view>
#include <sstream>
#include <iostream>
#include <stdexcept>
#include <string>

// Write both finite binary64 endpoints in hexadecimal for lossless decoding.
static void bounds(const capd::interval& value) {
  if (!std::isfinite(value.leftBound()) || !std::isfinite(value.rightBound()))
    throw std::runtime_error("nonfinite enclosure");
  std::cout << "[\"" << std::hexfloat << value.leftBound() << "\",\""
            << value.rightBound() << "\"]";
}
// Preserve state-coordinate order when writing the interval box.
static void vector(const capd::IVector& value) {
  std::cout << '[';
  for (unsigned i = 0; i < value.dimension(); ++i) {
    if (i) std::cout << ',';
    bounds(value[i]);
  }
  std::cout << ']';
}
// Select the CAPD expression grammar for each authored vector field.
static const char* definition(const std::string& name) {
  if (name == "constant") return "var:x;fun:2;";
  if (name == "exponential") return "var:x;fun:x;";
  if (name == "riccati" || name == "riccati_long") return "var:x;fun:x*x;";
  if (name == "oscillator" || name == "oscillator_long") return "var:x,y;fun:y,-x;";
  if (name == "time_growth") return "time:t;var:x;fun:t*x;";
  if (name == "turnaround") return "time:t;var:x;fun:1-8*t;";
  if (name == "noncommuting") return "time:t;var:x,y,z;fun:y,t*z,0;";
  if (name == "two_rate") return "var:x,y;fun:-x,-8*y;";
  throw std::runtime_error("unknown IVP: " + name);
}
// Count state coordinates, excluding the independent time variable.
static unsigned dimension(const std::string& name) {
  if (name == "noncommuting") return 3;
  return name == "oscillator" || name == "oscillator_long" || name == "two_rate" ? 2 : 1;
}
// Return the largest admitted duration of a single retained trajectory piece.
static double stepCap(const std::string& name) {
  if (name == "oscillator_long") return 1.0 / 8.0;
  return name == "two_rate" ? 1.0 / 64.0 : 1.0 / 16.0;
}
// Exact dyadic horizon [0, H]; H is a whole number of step caps.
static double horizon(const std::string& name) {
  if (name == "oscillator_long") return 8;
  if (name == "riccati_long") return 0.5;
  return 0.25;
}
// Retain the vector field and its order-12 solver together for fresh or reused integration.
struct Prepared {
  capd::IMap field;
  capd::IOdeSolver solver;
  capd::ITimeMap integrate;
  explicit Prepared(const std::string& name)
      : field(definition(name)),
        solver(field, 12), integrate(solver) {
    solver.setMaxStep(stepCap(name));
  }
};
// Expose the time enclosure of each consecutive knot for the external step audit.
struct AuditedCurve : capd::ITimeMap::SolutionCurve {
  AuditedCurve() : capd::ITimeMap::SolutionCurve(0) {}
  const Domain& timeDomains() const { return domain; }
  void checkStepCap(double cap) const {
    if (domain.size() != getNumberOfPieces() + 1)
      throw std::runtime_error("missing piece domain");
    for (unsigned i = 1; i < domain.size(); ++i) {
      const auto duration = domain[i] - domain[i - 1];
      if (duration.leftBound() <= 0 || duration.rightBound() > cap)
        throw std::runtime_error("invalid piece duration or exceeded step cap");
    }
  }
};
// Own the complete piecewise solution from time zero, its initial box, endpoint and tube hull.
struct Outcome {
  capd::IVector initial, end, tube;
  AuditedCurve solution;
  Outcome(Prepared& prepared, const std::string& name, bool uncertain)
      : initial(dimension(name)), end(dimension(name)), tube(dimension(name)) {
    const double radius = uncertain ? 1.0 / 1024.0 : 0;
    for (unsigned i = 0; i < initial.dimension(); ++i) {
      const double center = i == 0 || name == "two_rate" || (name == "noncommuting" && i == 2) ? 1 : 0;
      initial[i] = center == 0 ? capd::interval(-radius, radius)
                               : capd::interval(1 - radius, 1 + radius);
    }
    capd::C0Rect2Set set(initial, 0);
    // TimeMap replaces the solver's maxStep with the remaining horizon.
    // Exact checkpoints enforce the common cap without disabling adaptation.
    const double cap = stepCap(name), end_time = horizon(name);
    const unsigned checkpoints = static_cast<unsigned>(end_time / cap);
    for (unsigned checkpoint = 1; checkpoint <= checkpoints; ++checkpoint)
      end = prepared.integrate(capd::interval(checkpoint * cap), set, solution);
    if (solution.getLeftDomain() != 0 || solution.getRightDomain() != end_time)
      throw std::runtime_error("incomplete horizon");
    tube = solution(capd::interval(0, end_time));
    solution.checkStepCap(cap);
  }
};
// Publish one completed case with the retained piece count and every knot enclosure.
static void record(const std::string& name, bool uncertain, const Outcome& result) {
  std::cout << "{\"kind\":\"certificate\",\"solver\":\"capd\",\"case\":\"" << name
            << (uncertain ? "_box" : "_point")
            << "\",\"status\":\"certified\",\"encoding\":\"ieee_hex\",\"order\":12,\"initial\":";
  vector(result.initial);
  std::cout << ",\"start\":"; bounds(capd::interval(0));
  std::cout << ",\"end_time\":"; bounds(capd::interval(horizon(name)));
  std::cout << ",\"end\":"; vector(result.end);
  std::cout << ",\"tube\":"; vector(result.tube);
  std::cout << ",\"time_domains\":[";
  bool first = true;
  for (const auto& time : result.solution.timeDomains()) {
    if (!first) std::cout << ',';
    bounds(time);
    first = false;
  }
  std::cout << "],\"pieces\":" << result.solution.getNumberOfPieces() << "}\n";
}
// Compare both interval bounds coordinate by coordinate for fresh and reused runs.
static bool same(const capd::IVector& a, const capd::IVector& b) {
  if (a.dimension() != b.dimension()) return false;
  for (unsigned i = 0; i < a.dimension(); ++i)
    if (a[i].leftBound() != b[i].leftBound() || a[i].rightBound() != b[i].rightBound())
      return false;
  return true;
}
// Time integration and destruction after warmup. Recheck endpoint and tube bounds after each mode.
static void benchmark(const std::string& name, bool uncertain, unsigned iterations, unsigned samples) {
  Prepared prepared(name);
  capd::IVector referenceEnd(dimension(name)), referenceTube(dimension(name));
  {
    Outcome expected(prepared, name, uncertain);
    record(name, uncertain, expected);
    referenceEnd = expected.end;
    referenceTube = expected.tube;
  }
  for (const std::string mode : {"reuse", "fresh"}) {
    auto run = [&] {
      if (mode == "fresh") {
        Prepared fresh(name);
        Outcome result(fresh, name, uncertain);
        asm volatile("" : : "g"(&result) : "memory");
      } else {
        Outcome result(prepared, name, uncertain);
        asm volatile("" : : "g"(&result) : "memory");
      }
    };
    for (unsigned i = 0; i < 8; ++i) run();
    for (unsigned sample = 0; sample < samples; ++sample) {
      auto start = std::chrono::steady_clock::now();
      for (unsigned i = 0; i < iterations; ++i) run();
      auto elapsed = std::chrono::duration_cast<std::chrono::nanoseconds>(
          std::chrono::steady_clock::now() - start).count();
      std::cout << "{\"kind\":\"timing\",\"solver\":\"capd\",\"case\":\"" << name
                << (uncertain ? "_box" : "_point") << "\",\"mode\":\"" << mode
                << "\",\"sample\":" << sample << ",\"iterations\":" << iterations
                << ",\"total_ns\":" << elapsed << "}\n";
    }
    Outcome repeated(prepared, name, uncertain);
    Prepared fresh(name);
    Outcome recreated(fresh, name, uncertain);
    if (!same(repeated.end, referenceEnd) || !same(repeated.tube, referenceTube)
        || !same(recreated.end, referenceEnd) || !same(recreated.tube, referenceTube))
      throw std::runtime_error("history-dependent output: " + name);
  }
}
// Accept the same unsigned decimal counts and optional leading plus as the Rust adapter.
static unsigned measurementCount(std::string_view text, unsigned lower, unsigned upper) {
  if (!text.empty() && text.front() == '+') text.remove_prefix(1);
  unsigned value = 0;
  const auto end = text.data() + text.size();
  const auto parsed = std::from_chars(text.data(), end, value);
  if (parsed.ec != std::errc{} || parsed.ptr != end || value < lower || value > upper)
    throw std::runtime_error("invalid measurement bounds");
  return value;
}
// Emit the point and box certificate for every field, with optional timing samples.
int main(int argc, char** argv) {
  try {
    if (argc != 1 && argc != 3) throw std::runtime_error("usage: [iterations samples]");
    const unsigned iterations = argc == 3 ? measurementCount(argv[1], 1, 100000) : 1;
    const unsigned samples = argc == 3 ? measurementCount(argv[2], 0, 100) : 0;
    for (const std::string name : {"constant", "exponential", "riccati", "oscillator", "time_growth", "turnaround", "noncommuting", "two_rate", "oscillator_long", "riccati_long"})
      for (bool uncertain : {false, true}) benchmark(name, uncertain, iterations, samples);
  } catch (const std::exception& error) {
    std::cerr << error.what() << '\n';
    return 1;
  }
}
