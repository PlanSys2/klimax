// Copyright 2026 Intelligent Robotics Lab
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#include "klimax/check.hpp"
#include "klimax/solve.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <map>
#include <new>
#include <optional>
#include <sstream>
#include <stop_token>
#include <string>
#include <unordered_map>
#include <unordered_set>
#include <utility>
#include <vector>

#include "hddl/model.hpp"
#include "hddl/parser.hpp"
#include "hddl/split.hpp"
#include "kairos/diagnostics.hpp"
#include "pddl/lexer.hpp"
#include "schedule.hpp"
#include "search/lifted.hpp"
#include "search/sat.hpp"
#include "search/total_order.hpp"
#include "tdg/grounder.hpp"
#include "verify/verifier.hpp"

namespace klimax
{

namespace
{

// The search that does not ground: seconds before grounding and the least it runs at once
constexpr double kLiftedFirst = 0.03;
constexpr double kLiftedPiece = 0.005;
// The part of the time of the search that does not ground and of the one by satisfiability:
// in the first kEarly seconds, where most plans come from the search of the ground problem,
// and after them. Measured on the total-order benchmark of IPC 2023
constexpr double kEarly = 1.0;
constexpr double kLiftedShare[2] = {0.25, 0.2};
constexpr double kSatShare[2] = {0.0, 0.5};
// Where satisfiability is the way, the solver has few conflicts (hundreds) and the plan comes
// within a dozen layers: past these, its part of the time is this one
constexpr uint64_t kSatHard = 1500;
constexpr size_t kSatDeep = 12;
constexpr double kSatHardShare = 0.1;

void append(
  std::vector<Diagnostic> & out, const std::vector<kairos::Diagnostic> & in,
  std::string_view source)
{
  for (const kairos::Diagnostic & d : in) {
    Diagnostic r;
    r.severity = d.severity == kairos::Severity::Error ? Severity::Error :
      d.severity == kairos::Severity::Warning ? Severity::Warning : Severity::Note;
    r.code = d.code;
    r.message = d.message;
    if (d.location) {
      r.file = d.location->file;
      r.line = d.location->line;
      r.column = d.location->column;
    }
    r.rendered = kairos::to_string(d, source);
    out.push_back(std::move(r));
  }
}

// Names as first written in the domain or the problem. HDDL does not distinguish case and
// Klimax works in lower case, but the plan is for tools that may: the verifier of the IPC, in
// its strict mode, wants the spelling of the input.
using Spelling = std::unordered_map<std::string, std::string>;

// Whether an abstract task can be decomposed, through its methods, into itself
bool recursive(const hddl::Model & m)
{
  const size_t n = m.tasks.size();
  std::vector<std::vector<uint32_t>> next(n);
  for (const hddl::MethodInfo & method : m.methods) {
    for (const hddl::Step & step : method.network.steps) {
      if (!m.tasks[step.task].primitive) {
        next[method.task.value()].push_back(step.task.value());
      }
    }
  }
  // Depth first, without recursion: 0 not seen, 1 on the path, 2 done
  std::vector<uint8_t> state(n, 0);
  for (uint32_t root = 0; root < n; ++root) {
    if (state[root] != 0) {
      continue;
    }
    std::vector<std::pair<uint32_t, size_t>> stack{{root, 0}};
    state[root] = 1;
    while (!stack.empty()) {
      auto & [task, child] = stack.back();
      if (child == next[task].size()) {
        state[task] = 2;
        stack.pop_back();
        continue;
      }
      const uint32_t to = next[task][child++];
      if (state[to] == 1) {
        return true;
      }
      if (state[to] == 0) {
        state[to] = 1;
        stack.emplace_back(to, 0);
      }
    }
  }
  return false;
}

// The features a model uses: those of PDDL, from Kairos, and those of the hierarchy
std::vector<std::string> features_of(const hddl::Model & m)
{
  std::vector<std::string> out;
  for (uint8_t f = 0; f < static_cast<uint8_t>(kairos::sem::Feature::Count); ++f) {
    const auto feature = static_cast<kairos::sem::Feature>(f);
    if (m.objects.features.contains(feature)) {
      out.emplace_back(kairos::sem::to_string(feature));
    }
  }
  bool partial = false, preconditions = false, free = false, empty = false;
  bool constraints = false, durative = false, durations = false, times = false;
  bool states = !m.initial.states.empty();
  for (const hddl::MethodInfo & method : m.methods) {
    if (method.artificial) {
      continue;
    }
    const hddl::Network & net = method.network;
    partial = partial || !net.total_order;
    preconditions = preconditions || method.precondition_action >= 0;
    empty = empty || net.steps.empty();
    constraints = constraints || !net.constraints.empty() || !net.sorts.empty();
    durative = durative || method.condition.valid() || !method.durations.empty();
    durations = durations || !method.durations.empty();
    times = times || !net.times.empty();
    states = states || !net.states.empty();
    for (uint32_t p = 0; p < method.params.size() && !free; ++p) {
      free = std::none_of(method.task_args.begin(), method.task_args.end(),
          [p](const hddl::Arg & a) {return a.variable && a.index == p;});
    }
  }
  times = times || !m.initial.times.empty();
  const std::pair<bool, const char *> hierarchy[] = {
    {m.has_htn, "hierarchy"},
    {m.has_htn && !m.initial.total_order, "partial-order-initial"},
    {partial, "partial-order-methods"},
    {recursive(m), "recursion"},
    {preconditions, "method-preconditions"},
    {free, "free-method-parameters"},
    {empty, "empty-methods"},
    {constraints || !m.initial.constraints.empty() || !m.initial.sorts.empty(),
      "method-constraints"},
    {m.has_goal, "goal"},
    {durative, "durative-methods"},
    {durations, "method-durations"},
    {times, "time-point-orderings"},
    {states, "state-constraints"}};
  for (const auto & [used, name] : hierarchy) {
    if (used) {
      out.emplace_back(name);
    }
  }
  return out;
}

Spelling spelling_of(std::string_view domain, std::string_view problem)
{
  Spelling spelling;
  for (std::string_view text : {domain, problem}) {
    for (const kairos::pddl::Token & token : kairos::pddl::tokenize(text)) {
      if (token.kind == kairos::pddl::TokenKind::Name) {
        std::string original(token.text);
        std::string lower = kairos::SymbolTable::to_lower(original);
        if (lower != original) {
          spelling.emplace(std::move(lower), std::move(original));
        }
      }
    }
  }
  return spelling;
}

std::string with_original_names(const std::string & plan, const Spelling & spelling)
{
  if (spelling.empty()) {
    return plan;
  }
  std::string out;
  out.reserve(plan.size());
  size_t at = 0;
  while (at < plan.size()) {
    size_t end = at;
    while (end < plan.size() && plan[end] != ' ' && plan[end] != '\n') {
      ++end;
    }
    auto found = spelling.find(plan.substr(at, end - at));
    out += found == spelling.end() ? plan.substr(at, end - at) : found->second;
    if (end < plan.size()) {
      out += plan[end];
    }
    at = end + 1;
  }
  return out;
}

// The decomposition of a verified plan in the public structures, with the spelling of the input
template<typename Out>
void fill(Out & result, verifier::Tree & tree, const Spelling & spelling)
{
  auto name = [&](std::string & word) {
      if (const auto it = spelling.find(word); it != spelling.end()) {
        word = it->second;
      }
    };
  for (verifier::Step & step : tree.steps) {
    PlanStep out;
    name(step.task);
    name(step.method);
    std::for_each(step.args.begin(), step.args.end(), name);
    std::for_each(step.params.begin(), step.params.end(), name);
    std::for_each(step.labels.begin(), step.labels.end(), name);
    out.id = std::move(step.id);
    out.task = std::move(step.task);
    out.args = std::move(step.args);
    out.primitive = step.primitive;
    out.method = std::move(step.method);
    out.params = std::move(step.params);
    out.subtasks = std::move(step.subtasks);
    out.labels = std::move(step.labels);
    out.start = step.start;
    out.end = step.end;
    out.order = std::move(step.order);
    out.precondition = std::move(step.precondition);
    out.applied_after = step.applied_after;
    out.applied_at = step.applied_at;
    out.applied_after_start_of = std::move(step.applied_after_start_of);
    out.applied_before_end_of = std::move(step.applied_before_end_of);
    result.steps_of_plan.push_back(std::move(out));
  }
  std::for_each(tree.root_labels.begin(), tree.root_labels.end(), name);
  result.sequence = std::move(tree.sequence);
  result.roots = std::move(tree.roots);
  result.root_labels = std::move(tree.root_labels);
  result.root_order = std::move(tree.root_order);
}

// The first line of `plan` whose action or decomposition is not in the ground problem
std::string first_missing(
  const hddl::Model & model, const tdg::Problem & ground, std::string_view plan)
{
  std::map<std::string, uint32_t> tasks;  // "name arg1 arg2" of each ground task
  for (uint32_t t = 0; t < ground.tasks.size(); ++t) {
    std::string key = model.tasks[ground.tasks[t].task].name;
    for (uint32_t o : ground.tasks[t].args) {
      key += " " + model.objects.objects.items[kairos::sem::ObjectId(o)].name;
    }
    tasks.emplace(std::move(key), t);
  }
  std::istringstream in{std::string(plan)};
  std::string line;
  bool inside = false;
  while (std::getline(in, line)) {
    for (char & c : line) {
      c = c == '(' || c == ')' || c == '\r' || c == '\t' ? ' ' :
        c >= 'A' && c <= 'Z' ? static_cast<char>(c - 'A' + 'a') : c;
    }
    std::istringstream words(line);
    std::vector<std::string> w;
    for (std::string word; words >> word; ) {
      w.push_back(word);
    }
    if (w.empty()) {
      continue;
    }
    if (w[0] == "==>" || w[0] == "<==") {
      inside = w[0] == "==>";
      continue;
    }
    if (!inside || w[0] == "root" || w.size() < 2) {
      continue;
    }
    std::string key = w[1];
    size_t i = 2;
    for (; i < w.size() && w[i] != "->"; ++i) {
      key += " " + w[i];
    }
    auto found = tasks.find(key);
    if (found == tasks.end()) {
      return "task (" + key + ")";
    }
    if (i + 1 < w.size()) {
      const auto & methods = ground.tasks[found->second].methods;
      const bool has = std::any_of(methods.begin(), methods.end(), [&](uint32_t m) {
            return model.methods[ground.methods[m].method].name == w[i + 1];
          });
      if (!has) {
        return "method " + w[i + 1] + " of (" + key + ")";
      }
    }
  }
  return "";
}

}  // namespace

CheckResult check(
  std::string_view domain, std::string_view problem, std::string_view domain_file,
  std::string_view problem_file)
{
  CheckResult result;
  auto d = hddl::parse_domain(domain, domain_file);
  append(result.diagnostics, d.diagnostics(), domain);
  auto p = hddl::parse_problem(problem, problem_file);
  append(result.diagnostics, p.diagnostics(), problem);
  if (!d.ok() || !p.ok()) {
    return result;
  }
  // Diagnostics of the model come from either file: rendered without the source line
  auto model = hddl::analyze(std::move(d).value(), std::move(p).value());
  append(result.diagnostics, model.diagnostics(), "");
  if (!model.ok()) {
    return result;
  }
  Summary & s = result.summary;
  s.types = model->domain.types.size();
  s.predicates = model->domain.predicates.items.size();
  s.actions = model->user_actions + model->pddl.durative_actions.size();
  s.tasks = model->tasks.size() - s.actions;
  s.methods = model->methods.size();
  s.objects = model->objects.objects.items.size();
  s.initial_tasks = model->initial.steps.size();
  s.has_goal = model->has_goal;
  s.total_order = model->total_order;
  s.features = features_of(model.value());
  result.ok = true;
  return result;
}

GroundResult ground(
  std::string_view domain, std::string_view problem, double seconds,
  std::string_view domain_file, std::string_view problem_file, std::string_view plan)
{
  GroundResult result;
  auto d = hddl::parse_domain(domain, domain_file);
  append(result.diagnostics, d.diagnostics(), domain);
  auto p = hddl::parse_problem(problem, problem_file);
  append(result.diagnostics, p.diagnostics(), problem);
  if (!d.ok() || !p.ok()) {
    return result;
  }
  auto model = hddl::analyze(std::move(d).value(), std::move(p).value());
  append(result.diagnostics, model.diagnostics(), "");
  if (!model.ok()) {
    return result;
  }
  kairos::BudgetConfig config;
  if (seconds > 0.0) {
    config.deadline = kairos::BudgetConfig::Clock::now() +
      std::chrono::duration_cast<kairos::BudgetConfig::Clock::duration>(
      std::chrono::duration<double>(seconds));
  }
  kairos::Budget budget(config);
  auto ground = tdg::ground(model.value(), &budget);
  append(result.diagnostics, ground.diagnostics(), "");
  if (!ground.ok()) {
    return result;
  }
  result.ok = true;
  result.unsolvable = ground->unsolvable;
  result.facts = ground->pddl.atoms.size();
  result.actions = ground->primitive_tasks;
  result.abstract_tasks = ground->tasks.size() - ground->primitive_tasks;
  result.methods = ground->methods.size();
  result.milliseconds = ground->stats.milliseconds;
  if (!plan.empty()) {
    result.missing = first_missing(ground->model, ground.value(), plan);
  }
  return result;
}

// The plan with the time and the duration of each action: "id time: (action args) [duration]",
// the line of a PDDL 2.1 plan after the id. `times` in the order of the actions; none: as it is
std::string with_times(const std::string & plan, const std::vector<verifier::Timed> & times)
{
  if (times.empty()) {
    return plan;
  }
  std::istringstream in(plan);
  std::string out;
  size_t step = 0;
  bool actions = false;
  char number[64];
  for (std::string line; std::getline(in, line); ) {
    if (line.rfind("root", 0) == 0) {
      actions = false;
    }
    const size_t space = line.find(' ');
    if (actions && space != std::string::npos && step < times.size()) {
      std::snprintf(number, sizeof(number), "%.3f", times[step].time);
      out += line.substr(0, space + 1) + number + ": (" + line.substr(space + 1) + ") [";
      std::snprintf(number, sizeof(number), "%.3f", times[step].duration);
      out += std::string(number) + "]\n";
      ++step;
    } else {
      out += line + "\n";
    }
    if (line.rfind("==>", 0) == 0) {
      actions = true;
    }
  }
  return out;
}

// A plan found with the start and the end of each durative action as two steps (the names of
// the ends are hddl::end_of()'s): the plan with one line per action, in the order they start;
// its actions; and what takes place, in order. False if it cannot be read
bool without_ends(
  const hddl::Model & model, const std::string & plan, std::string & clean,
  std::vector<verifier::Order::Action> & steps, std::vector<Happening> & happenings)
{
  std::unordered_map<std::string, uint32_t> task_of;
  for (uint32_t t = 0; t < model.tasks.size(); ++t) {
    task_of.emplace(model.tasks[hddl::TaskId(t)].name, t);
  }
  const std::string suffix = hddl::end_of("");
  std::unordered_map<std::string, std::vector<uint32_t>> running;  // by action: steps open
  std::unordered_set<std::string> ends;                            // ids of the lines taken out
  std::istringstream in(plan);
  bool actions = false;
  for (std::string line; std::getline(in, line); ) {
    std::istringstream words(line);
    std::vector<std::string> w;
    for (std::string word; words >> word; ) {
      w.push_back(word);
    }
    if (!w.empty() && w[0] == "root") {
      actions = false;
    }
    if (!actions || w.size() < 2) {
      // The lines of the tree, without the ends among the subtasks
      const size_t arrow = static_cast<size_t>(std::find(w.begin(), w.end(), "->") - w.begin());
      const size_t from = !w.empty() && w[0] == "root" ? 1 : arrow + 2;
      std::string kept;
      for (size_t i = 0; i < w.size(); ++i) {
        if (i < from || ends.count(w[i]) == 0) {
          kept += (kept.empty() ? "" : " ") + w[i];
        }
      }
      clean += (w.empty() ? line : kept) + "\n";
      actions = actions || line.rfind("==>", 0) == 0;
      continue;
    }
    std::string key;
    for (size_t i = 1; i < w.size(); ++i) {
      key += " " + (i == 1 && w[1].size() > suffix.size() &&
        w[1].compare(w[1].size() - suffix.size(), suffix.size(), suffix) == 0 ?
        w[1].substr(0, w[1].size() - suffix.size()) : w[i]);
    }
    const bool end = key != line.substr(line.find(' '));
    if (end) {
      auto open = running.find(key);
      if (open == running.end() || open->second.empty()) {
        return false;
      }
      happenings.push_back(Happening{open->second.front(), true});
      open->second.erase(open->second.begin());
      ends.insert(w[0]);
      continue;
    }
    const auto task = task_of.find(w[1]);
    if (task == task_of.end()) {
      return false;
    }
    verifier::Order::Action step{hddl::TaskId(task->second), {}};
    for (size_t i = 2; i < w.size(); ++i) {
      const auto object = model.objects.objects.find(w[i]);
      if (!object) {
        return false;
      }
      step.args.push_back(object->value());
    }
    const uint32_t index = static_cast<uint32_t>(steps.size());
    happenings.push_back(Happening{index, false});
    if (model.tasks[step.task].durative) {
      running[key].push_back(index);
    }
    steps.push_back(std::move(step));
    clean += line + "\n";
  }
  return true;
}

SolveResult solve(
  std::string_view domain, std::string_view problem, const SolveOptions & options,
  std::string_view domain_file, std::string_view problem_file)
{
  SolveResult result;
  const auto start = std::chrono::steady_clock::now();
  auto d = hddl::parse_domain(domain, domain_file);
  append(result.diagnostics, d.diagnostics(), domain);
  auto p = hddl::parse_problem(problem, problem_file);
  append(result.diagnostics, p.diagnostics(), problem);
  if (!d.ok() || !p.ok()) {
    return result;
  }
  auto model = hddl::analyze(std::move(d).value(), std::move(p).value());
  append(result.diagnostics, model.diagnostics(), "");
  if (!model.ok()) {
    return result;
  }
  if (!model->has_htn) {
    result.status = Status::Unsupported;
    result.message = "a problem without :htn is a PDDL problem: use Kairos";
    return result;
  }
  const bool timed_literals = std::any_of(
    model->problem.init.begin(), model->problem.init.end(),
    [](const kairos::ast::InitItem & item) {return item.time.has_value();});
  const bool temporal = !model->pddl.durative_actions.empty() || timed_literals;
  bool overlap = false;  // try with the start and the end of each durative action apart
  using Clock = kairos::BudgetConfig::Clock;
  auto seconds_since = [&](Clock::time_point t) {
      return std::chrono::duration<double>(Clock::now() - t).count();
    };
  auto since = [&]() {return 1000.0 * seconds_since(start);};
  std::optional<Clock::time_point> deadline;
  if (options.seconds > 0.0) {
    deadline = start + std::chrono::duration_cast<Clock::duration>(
      std::chrono::duration<double>(options.seconds));
  }
  // Three ways of searching share the time. The one that does not ground goes first for a
  // moment: when it finds a plan it does so at once in most problems. Then the problem is
  // grounded and searched, and the other two go on in between, in pieces: the first one for
  // kLiftedShare of the time passed, the one by satisfiability, once the problem is grounded,
  // for kSatShare, which grows after the first second. They have the rest if the search of the ground problem gives up. Looking for
  // the shortest plan needs that search alone: the first one runs then only if the problem
  // cannot be grounded in time
  search::Result found;
  search::LiftedSearch lifted(model.value());
  bool lifted_ended = false;
  bool answered = false;
  double lifted_seconds = 0.0;
  uint64_t lifted_expansions = 0;
  auto run_lifted = [&](std::optional<Clock::time_point> until) {
      const Clock::time_point from = Clock::now();
      kairos::BudgetConfig limits;
      limits.deadline = until;
      limits.check_period = std::chrono::microseconds(1000);
      kairos::Budget budget(limits);
      search::Result r;
      try {
        r = lifted.run(&budget);
      } catch (const std::bad_alloc &) {
        r.outcome = search::Outcome::Unsupported;
      }
      lifted_seconds += seconds_since(from);
      lifted_expansions = r.expansions;
      lifted_ended = r.outcome != search::Outcome::OutOfBudget || !r.message.empty();
      if (r.outcome == search::Outcome::Solved || r.outcome == search::Outcome::Unsolvable) {
        found = std::move(r);
        answered = true;
      }
    };
  auto sooner = [&](Clock::time_point t) {return deadline && *deadline < t ? *deadline : t;};
  auto in = [](double seconds) {
      return Clock::now() + std::chrono::duration_cast<Clock::duration>(
        std::chrono::duration<double>(seconds));
    };
  // For measuring: the search by satisfiability alone
  const bool only_sat = std::getenv("KLIMAX_SAT") != nullptr;
  // With partial order the search that does not ground is kept for when the others give no
  // answer: it takes one order of each network, and its plans are longer than theirs
  const bool sharing = model->total_order && !options.anytime && !only_sat;
  if (sharing && std::getenv("KLIMAX_NOT_GROUNDED") != nullptr) {
    run_lifted(deadline);  // for measuring: that search alone
    if (!answered) {
      found.outcome = search::Outcome::OutOfBudget;
      found.expansions = lifted_expansions;
      answered = true;
    }
  }
  if (sharing) {
    run_lifted(sooner(in(kLiftedFirst)));
  }
  const double lifted_ms = since();
  if (!answered) {
    // The budget of the ground problem asks for the time now and then: the other search takes
    // its pieces there, and stops this one when it has the answer
    std::stop_source stop;
    kairos::BudgetConfig config;
    config.stop = stop.get_token();
    config.deadline = deadline ? *deadline : start + std::chrono::hours(24 * 365);
    std::optional<search::SatSearch> by_sat;  // once the problem is grounded
    bool sat_ended = false;
    double sat_seconds = 0.0;
    uint64_t sat_conflicts = 0;
    // The seconds each of the two is due, added up as the time passes
    double lifted_due = lifted_seconds;
    double sat_due = 0.0;
    double accounted = seconds_since(start);
    auto run_sat = [&](std::optional<Clock::time_point> until) {
        const Clock::time_point from = Clock::now();
        kairos::BudgetConfig limits;
        limits.deadline = until;
        limits.check_period = std::chrono::microseconds(1000);
        kairos::Budget budget(limits);
        search::Result r;
        try {
          r = by_sat->run(&budget);
        } catch (const std::bad_alloc &) {
          r.outcome = search::Outcome::Unsupported;
        }
        sat_seconds += seconds_since(from);
        sat_conflicts = r.expansions;
        sat_ended = r.outcome != search::Outcome::OutOfBudget || !r.message.empty();
        if (r.outcome == search::Outcome::Solved) {
          found = std::move(r);
          answered = true;
        }
      };
    config.clock = [&]() {
        const double elapsed = seconds_since(start);
        const double passed = elapsed - accounted;
        accounted = elapsed;
        const int late = elapsed < kEarly ? 0 : 1;
        if (sharing && !lifted_ended && !answered) {
          lifted_due += kLiftedShare[late] * passed;
          const double more = lifted_due - lifted_seconds;
          if (more >= kLiftedPiece) {
            run_lifted(sooner(in(more)));
          }
        }
        if (by_sat && !sat_ended && !answered) {
          const bool hard = sat_conflicts > kSatHard || by_sat->layers() > kSatDeep;
          sat_due += (hard ? std::min(kSatHardShare, kSatShare[late]) :
            kSatShare[late]) * passed;
          const double more = sat_due - sat_seconds;
          if (more >= kLiftedPiece) {
            run_sat(sooner(in(more)));
          }
        }
        if (answered) {
          stop.request_stop();
        }
        return Clock::now();
      };
    std::optional<kairos::Budget> budget(std::in_place, config);
    auto ground = std::make_optional(tdg::ground(model.value(), &*budget));
    result.ground_ms = since() - lifted_ms;
    if (!answered && !ground->ok()) {
      const bool budget_out = !ground->diagnostics().empty() &&
        ground->diagnostics()[0].code == "ground.budget";
      if (!budget_out) {
        append(result.diagnostics, ground->diagnostics(), "");
        result.status = Status::Unsupported;
        result.message = "the problem cannot be grounded";
        return result;
      }
      found = search::Result();
      found.outcome = search::Outcome::OutOfBudget;
    } else if (!answered) {
      // With partial order too: it takes each network in one of the orders it allows
      if (!options.anytime) {
        by_sat.emplace(ground->value());
      }
      budget.emplace(config);
      search::Result grounded;
      try {
        search::Options how;
        how.anytime = options.anytime;
        if (options.on_plan) {
          how.on_plan = [&](const std::string & plan, size_t steps) {
              // Only plans that the verifier accepts leave the library. With durative actions
              // it is also who times the plan
              const bool check = options.verify || temporal;
              const verifier::Outcome checked =
                check ? verifier::verify(model.value(), plan) : verifier::Outcome{true, "", {}, {}};
              if (checked.valid) {
                options.on_plan(with_times(
                    with_original_names(plan, spelling_of(domain, problem)), checked.times),
                  steps);
              }
            };
        }
        if (only_sat) {
          run_sat(deadline);
          grounded.outcome = search::Outcome::OutOfBudget;
          grounded.expansions = sat_conflicts;
        } else {
          grounded = search::total_order(ground->value(), &*budget, how);
        }
      } catch (const std::bad_alloc &) {
        grounded = search::Result();
        grounded.outcome = search::Outcome::OutOfBudget;
        grounded.message = "out of memory";
      }
      if (!answered) {
        found = std::move(grounded);
      }
    }
    // The search of the ground problem gave up: the other two take turns, each time longer
    // (or does not take the problem: numbers)
    if (!answered && !only_sat && (found.outcome == search::Outcome::OutOfBudget ||
      found.outcome == search::Outcome::Unsupported))
    {
      const search::Result refused = found;
      auto over = [&]() {return deadline && Clock::now() >= *deadline;};
      for (double piece = 0.05; !answered && !over() &&
        (!lifted_ended || (by_sat && !sat_ended)); piece *= 2.0)
      {
        if (!lifted_ended) {
          run_lifted(sooner(in(piece)));
        }
        if (by_sat && !sat_ended && !answered) {
          run_sat(sooner(in(piece)));
        }
      }
      if (!answered && refused.outcome == search::Outcome::Unsupported) {
        // Nobody answered: out of time if the others could go on, not supported if they
        // could not either
        found = refused;
        if (over()) {
          found.outcome = search::Outcome::OutOfBudget;
        }
      }
    }
    by_sat.reset();
  }
  result.search_ms = since() - result.ground_ms;
  result.expansions = found.expansions;
  result.steps = found.steps;
  result.plans = found.plans;
  result.optimal = found.optimal;
  result.cost = found.cost;
  result.message = std::move(found.message);
  switch (found.outcome) {
    case search::Outcome::Solved:
      result.status = Status::Solved;
      {
        const Spelling spelling = spelling_of(domain, problem);
        result.plan = with_original_names(found.plan, spelling);
        // The verifier is also who values a plan of a search that does not (found.cost), and
        // who times a plan with durative actions
        if (options.verify || options.decomposition || temporal ||
          (model.value().problem.metric && !found.cost))
        {
          verifier::Tree tree;
          verifier::Order order;
          const verifier::Outcome checked = verifier::verify(
            model.value(), found.plan, options.decomposition ? &tree : nullptr,
            temporal ? &order : nullptr);
          // With one action after another the times break a constraint that others may meet
          std::vector<verifier::Timed> rescued;
          if (!checked.valid && checked.only_times && order.complete) {
            rescued = schedule(model.value(), order.actions, order.before);
            if (!rescued.empty() &&
              !verifier::verify(model.value(), with_times(found.plan, rescued)).valid)
            {
              rescued.clear();
            }
          }
          if (!rescued.empty()) {
            result.plan = with_times(result.plan, rescued);
            result.makespan = 0.0;
            for (const verifier::Timed & t : rescued) {
              result.makespan = std::max(*result.makespan, t.time + t.duration);
            }
            if (options.decomposition) {
              verifier::verify(model.value(), with_times(found.plan, rescued), &tree);
              fill(result, tree, spelling);
            }
            break;
          }
          if (!checked.valid && checked.constraint) {
            result.status = Status::Unsupported;
            result.message = "the plan found does not meet a constraint on the states of the "
              "plan (" + checked.reason + "): those are checked, not planned with yet";
            result.plan.clear();
            break;
          }
          overlap = !checked.valid && temporal && !timed_literals;
          if (!checked.valid && (temporal || checked.only_times)) {
            // Found taking each durative action as one step: where that is not enough (an
            // action needs what another gives only while it runs) the plan is not one
            result.status = Status::Unsupported;
            result.message = checked.reason.rfind("unsupported: ", 0) == 0 ?
              checked.reason.substr(13) :
              "the plan found with each durative action as one step is not valid (" +
              checked.reason + "): actions that must overlap, and constraints on times and "
              "durations that the first plan found does not meet, are not planned with yet";
            result.plan.clear();
            break;
          }
          if (!checked.valid) {
            result.status = Status::InternalError;
            result.message = "the plan found is not valid: " + checked.reason;
            result.plan.clear();
            break;
          }
          if (!checked.times.empty()) {
            // One action after another is a plan; with the actions as early as the hierarchy
            // and what they read and write allow, a shorter one, if the verifier takes it
            std::vector<verifier::Timed> times = checked.times;
            if (order.complete) {
              const std::vector<verifier::Timed> earlier =
                schedule(model.value(), order.actions, order.before);
              verifier::Tree timed;
              const verifier::Outcome taken = earlier.empty() ? verifier::Outcome{} :
                verifier::verify(model.value(), with_times(found.plan, earlier),
                  options.decomposition ? &timed : nullptr);
              if (taken.valid) {
                times = earlier;
                tree = std::move(timed);
              } else if (!earlier.empty() && std::getenv("KLIMAX_TRACE_SCHEDULE") != nullptr) {
                std::fprintf(stderr, "schedule: not taken: %s\n", taken.reason.c_str());
              }
            }
            result.plan = with_times(result.plan, times);
            result.makespan = 0.0;
            for (const verifier::Timed & t : times) {
              result.makespan = std::max(*result.makespan, t.time + t.duration);
            }
          }
          if (checked.metric && found.cost && std::abs(*checked.metric - *found.cost) >
            1e-6 * std::max(1.0, std::abs(*checked.metric)))
          {
            result.status = Status::InternalError;
            result.message = "the search and the verifier value the plan differently";
            result.plan.clear();
            break;
          }
          result.cost = checked.metric;
          if (options.decomposition) {
            fill(result, tree, spelling);
          }
        }
      }
      break;
    case search::Outcome::Unsolvable:
      result.status = Status::Unsolvable;
      if (temporal) {
        // Only of the plans with one durative action after another
        overlap = !timed_literals;
        result.status = Status::Unsupported;
        result.message = "no plan with each durative action as one step: actions that must "
          "overlap are not planned yet";
      }
      break;
    case search::Outcome::OutOfBudget:
      result.status = Status::Timeout;
      break;
    case search::Outcome::Unsupported:
      result.status = Status::Unsupported;
      break;
  }
  if (overlap && result.status == Status::Unsupported) {
    // No plan with each durative action as one step: with its start and its end as two, so
    // that others can come between them. Kairos then says when each takes place, if the
    // durations and what must hold meanwhile allow that order
    kairos::BudgetConfig limits;
    limits.deadline = deadline ? *deadline : start + std::chrono::hours(24 * 365);
    kairos::Budget budget(limits);
    auto ground = tdg::ground(model.value(), &budget, true);
    search::Result apart;
    if (ground.ok()) {
      try {
        apart = search::total_order(ground.value(), &budget, {});
      } catch (const std::bad_alloc &) {
        apart.outcome = search::Outcome::OutOfBudget;
      }
    }
    std::string clean;
    std::vector<verifier::Order::Action> steps;
    std::vector<Happening> happenings;
    if (apart.outcome == search::Outcome::Solved &&
      without_ends(model.value(), apart.plan, clean, steps, happenings))
    {
      // What the hierarchy says of the times, from the tree of the plan
      verifier::Order order;
      const bool ordered = verifier::decomposition(model.value(), clean, order) &&
        order.complete;
      const std::vector<verifier::Timed> times =
        schedule(model.value(), steps, happenings, ordered ? &order : nullptr);
      verifier::Tree tree;
      const verifier::Outcome checked = times.empty() ? verifier::Outcome{} :
        verifier::verify(model.value(), with_times(clean, times),
          options.decomposition ? &tree : nullptr);
      if (checked.valid) {
        const Spelling spelling = spelling_of(domain, problem);
        result.status = Status::Solved;
        result.message = apart.message + ", the starts and the ends of the actions apart";
        result.plan = with_times(with_original_names(clean, spelling), times);
        result.steps = steps.size();
        result.plans = 1;
        result.optimal = false;
        result.cost = checked.metric;
        result.makespan = 0.0;
        for (const verifier::Timed & t : times) {
          result.makespan = std::max(*result.makespan, t.time + t.duration);
        }
        if (options.decomposition) {
          fill(result, tree, spelling);
        }
      } else {
        result.message = "a plan with the starts and the ends of its actions in an order that "
          "has no valid times (" + (times.empty() ? std::string("Kairos finds none") :
          checked.reason) + "): the searches do not look at durations yet";
      }
    } else if (apart.outcome == search::Outcome::OutOfBudget) {
      result.status = Status::Timeout;
    }
    result.expansions += apart.expansions;
    result.search_ms = since() - result.ground_ms;
  }
  return result;
}

std::string_view to_string(Status status)
{
  switch (status) {
    case Status::Solved: return "solved";
    case Status::Unsolvable: return "unsolvable";
    case Status::Timeout: return "timeout";
    case Status::Unsupported: return "unsupported";
    case Status::InternalError: return "internal error";
    default: return "invalid input";
  }
}

VerifyResult verify(
  std::string_view domain, std::string_view problem, std::string_view plan,
  std::string_view domain_file, std::string_view problem_file, bool decomposition)
{
  VerifyResult result;
  auto d = hddl::parse_domain(domain, domain_file);
  append(result.diagnostics, d.diagnostics(), domain);
  auto p = hddl::parse_problem(problem, problem_file);
  append(result.diagnostics, p.diagnostics(), problem);
  if (!d.ok() || !p.ok()) {
    result.reason = "the domain or the problem has errors";
    return result;
  }
  auto model = hddl::analyze(std::move(d).value(), std::move(p).value());
  append(result.diagnostics, model.diagnostics(), "");
  if (!model.ok()) {
    result.reason = "the domain or the problem has errors";
    return result;
  }
  verifier::Tree tree;
  verifier::Outcome outcome = verifier::verify(
    model.value(), plan, decomposition ? &tree : nullptr);
  result.valid = outcome.valid;
  result.reason = std::move(outcome.reason);
  result.metric = outcome.metric;
  if (!outcome.times.empty()) {
    result.makespan = 0.0;
    for (const verifier::Timed & t : outcome.times) {
      result.makespan = std::max(*result.makespan, t.time + t.duration);
    }
  }
  if (result.valid && decomposition) {
    fill(result, tree, spelling_of(domain, problem));
  }
  return result;
}

}  // namespace klimax
