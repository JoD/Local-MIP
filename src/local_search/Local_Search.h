/*=====================================================================================

    Filename:     Local_Search.h

    Description:
        Version:  2.0

    Author:       Peng Lin, peng.lin.csor@gmail.com

    Organization: Shaowei Cai Group

=====================================================================================*/

#pragma once
#include "../model_data/Model_Con.h"
#include "../model_data/Model_Manager.h"
#include "../utils/global_defs.h"
#include "context/context.h"
#include "incumbent_trace.h"
#include "neighbor/neighbor.h"
#include "restart/restart.h"
#include "scoring/scoring.h"
#include "search_index.h"
#include "start/start.h"
#include "weight/weight.h"
#include <algorithm>
#include <atomic>
#include <cassert>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <limits>
#include <mutex>
#include <random>
#include <string>
#include <unordered_set>
#include <vector>

class Local_Search
{
private:
  const Model_Manager* m_model_manager;

  const std::vector<bool>& m_con_is_equality;

  const std::vector<double>& m_var_obj_cost;

  std::vector<double> m_var_current_value;

  std::vector<double> m_var_best_value;

  std::vector<size_t> m_var_allow_inc_step;

  std::vector<size_t> m_var_allow_dec_step;

  std::vector<size_t> m_var_last_inc_step;

  std::vector<size_t> m_var_last_dec_step;

  std::vector<double> m_var_LB_feas_delta;

  std::vector<double> m_var_UB_feas_delta;

  std::vector<double> m_var_lift_delta;

  std::unordered_set<size_t> m_feas_touch_vars;

  bool m_is_keep_feas;

  bool m_strict_feas;

  bool m_break_eq_feas;

  std::vector<double> m_op_var_deltas;

  std::vector<size_t> m_op_var_idxs;

  size_t m_op_size;

  std::vector<uint32_t> m_binary_op_stamp;

  uint32_t m_binary_op_stamp_token;

  std::vector<size_t> m_con_weight;

  std::vector<double> m_con_activity;

  std::vector<double> m_con_constant;

  std::vector<size_t> m_con_unsat_idxs;

  std::vector<size_t> m_con_pos_in_unsat_idxs;

  std::vector<size_t> m_con_sat_idxs;

  std::vector<size_t> m_con_pos_in_sat_idxs;

  std::vector<size_t> m_dirty_con_idxs;

  std::vector<unsigned char> m_con_activity_is_dirty;

  size_t m_activity_period;

  size_t m_activity_hits;

  bool m_activity_dirty;

  bool m_use_exact_double_activity;

  size_t m_cur_step;

  std::mt19937 m_rng;

  size_t m_tabu_base;

  size_t m_tabu_variation;

  bool m_is_found_feasible;

  bool m_current_obj_breakthrough;

  size_t m_last_improve_step;

  size_t m_bms_unsat_con;

  size_t m_bms_mtm_unsat_op;

  size_t m_bms_sat_con;

  size_t m_bms_mtm_sat_op;

  size_t m_bms_flip_op;

  size_t m_bms_easy_op;

  size_t m_bms_random_op;

  double m_best_obj;

  Incumbent_Trace m_incumbent_trace;

  std::atomic<double> m_logged_obj_value;

  // Held by the searching thread while it writes the best solution, so that copy_best_solution() can be
  // called from another thread meanwhile. The searching thread itself reads it without the lock.
  mutable std::mutex m_best_mutex;

  // Atomic because terminate() is called from another thread than the one inside run_search: with a plain
  // bool the loop's exit test can be hoisted out of a spell of iterations that touch nothing else, and the
  // search then never stops.
  std::atomic<bool> m_terminated;

  // Search-state lifetime, for resume_search(): whether the init prologue has run on this object, and
  // whether the next run_search() should skip it. In-class initializers, so the constructor is untouched.
  bool m_initialized = false;

  bool m_skip_init = false;

  std::string m_sol_path;

  size_t m_min_unsat_con;

  size_t m_var_num;

  size_t m_con_num;

  size_t m_obj_var_num;

  bool m_has_objective;

  bool m_is_unbounded;

  double m_best_lift_score;

  long m_best_neighbor_score;

  long m_best_neighbor_subscore;

  size_t m_best_age;

  size_t m_best_var_idx;

  double m_best_delta;

  Search_Index m_index;

  Readonly_Ctx m_readonly_ctx;

  Start::Start_Ctx m_start_ctx;

  Restart::Restart_Ctx m_restart_ctx;

  Weight::Weight_Ctx m_weight_ctx;

  Scoring::Lift_Ctx m_lift_ctx;

  Scoring::Neighbor_Ctx m_scoring_ctx;

  Neighbor::Neighbor_Ctx m_neighbor_ctx;

  Start m_start;

  Restart m_restart;

  Weight m_weight;

  Scoring m_scoring;

  std::vector<Neighbor> m_explore_neighbor_list;

  template <typename Activity>
  inline bool con_sat(size_t p_con_idx, Activity p_activity) const;

  inline void insert_unsat(size_t p_con_idx);

  inline void delete_unsat(size_t p_con_idx);

  inline void insert_sat(size_t p_con_idx);

  inline void delete_sat(size_t p_con_idx);

  double lift_move_operation(size_t p_term_idx, size_t p_var_idx);

  // The same for a binary variable, from the index.
  double lift_flip_operation(size_t p_var_idx) const;

  void update_lift_deltas_around(size_t p_var_idx);

  inline void update_best_solution();

  inline void publish_best_obj();

  void normalize_domain_values(std::vector<double>& p_values,
                               const char* p_source) const;

  bool verify_domain_values(const std::vector<double>& p_values) const;

  bool verify_solution() const;

  bool verify_index() const;

  bool solve_objective_only();

  template <typename Accumulator>
  bool solve_objective_only_impl();

  void init_state();

  void refresh_activities();

  void refresh_index();

  void refresh_dirty_activities();

  inline void mark_activity_dirty(size_t p_con_idx);

  template <typename Accumulator>
  void refresh_activities_impl();

  template <typename Accumulator>
  Accumulator compute_activity(const Model_Con& p_con,
                               const double* p_var_values) const;

  template <typename Accumulator, bool Track_Dirty>
  void update_affected_activities(const Model_Var& p_model_var,
                                  double p_delta);

  void update_indexed_activities(size_t p_var_idx, double p_delta);

  // Tell the index whether a variable of the objective can still improve
  // it.
  void update_open_term(size_t p_var_idx);

  bool can_use_exact_double_activity() const;

  bool con_allows_exact_double_activity(const Model_Con& p_con) const;

  void configure_activity_arithmetic();

  double checked_move_value(size_t p_var_idx,
                            double p_delta,
                            const char* p_source) const;

  inline void reset_op(bool p_require_positive);

  bool lift_move();

  bool explore_neighbor(std::vector<Neighbor>& p_explore_neighbors);

  void apply_move(size_t p_var_idx, double p_delta);

  void apply_checked_move(size_t p_var_idx,
                          double p_delta,
                          const char* p_source);

  void reset_after_restart();

  void init_data();

public:
  using Start_Cbk = Start::Start_Cbk;

  using Restart_Cbk = Restart::Restart_Cbk;

  using Weight_Cbk = Weight::Weight_Cbk;

  using Lift_Scoring_Cbk = Scoring::Lift_Cbk;

  using Neighbor_Scoring_Cbk = Scoring::Neighbor_Cbk;

  using Neighbor_Cbk = Neighbor::Neighbor_Cbk;

  explicit Local_Search(const Model_Manager* p_model_manager,
                        double p_opt_tolerance = k_default_opt_tolerance);

  ~Local_Search();

  int run_search(const std::vector<double>& p_start_solution = {},
                 const std::vector<char>& p_start_mask = {});

  bool finalize_result();

  // Re-enter the search loop on the state a previous run_search() / resume_search() left behind, without
  // re-initializing it: the assignment, the constraint weights, the tabu ages, the step counters and the
  // best solution found are all kept. A search that is stopped and restarted (Exact pauses it between
  // solve calls) therefore accumulates progress instead of starting over, and entry is O(1) rather than
  // O(model). Falls back to a full initialization -- from p_start_solution, as run_search would -- when
  // this object has no initialized state yet.
  // PRE: clear_terminate() was called since the last terminate(), from the controlling thread.
  int resume_search(const std::vector<double>& p_start_solution = {});

  // Re-arm the terminate flag for a following run_search()/resume_search(). Call it from the thread that
  // calls terminate(), before handing the search to its own thread: clearing the flag on the searching
  // thread instead would race -- and lose -- a terminate() issued before that thread got going.
  void clear_terminate() { m_terminated = false; }

  // Fold a constraint appended to the Model_Manager (via Model_Manager::append_constraint) into the
  // current search state: grow the per-constraint vectors, compute its activity under the current
  // assignment, and insert it into the sat/unsat index structures. O(nnz of the constraint); no full
  // re-init. The constraint must be the one just appended (index == current con_count()).
  void add_constraint(size_t p_con_idx);

  // The same for a variable appended to the Model_Manager (via Model_Manager::append_variable): grow the
  // per-variable vectors and seed the new column with a value inside its bounds. It occurs in no
  // constraint and carries no objective term (append_variable's contract), so no activity changes and the
  // search may keep running. O(1). The variable must be the one just appended (index == var_count()).
  void add_variable(size_t p_var_idx);

  // Re-seed the current assignment from p_start_solution and recompute the activities -- the same work
  // the search does at its own restarts (reset_after_restart) -- while keeping the constraint weights and
  // the best solution found. For handing a live search a solution found elsewhere. O(nnz).
  void restart_from(const std::vector<double>& p_start_solution);

  // Run the init prologue (init_data + start values + activities) without entering the search loop, so
  // the search state can be set up and inspected directly (used by the incremental-maintenance tests).
  void initialize(const std::vector<double>& p_start_solution = {});

  // Recompute every constraint's activity from the current assignment and check it against the cached
  // value and the sat/unsat index structures; returns false on any inconsistency. Test/debug helper.
  bool verify_state_consistent() const;

  size_t con_count() const { return m_con_num; }
  size_t var_count() const { return m_var_num; }
  bool is_initialized() const { return m_initialized; }
  size_t unsat_count() const { return m_con_unsat_idxs.size(); }
  double con_activity(size_t p_con_idx) const { return m_con_activity[p_con_idx]; }

  void output_result() const;

  void configure_incumbent_trace(bool p_enabled, double p_time_limit);

  void start_incumbent_trace(
      std::chrono::steady_clock::time_point p_start_time);

  void finish_incumbent_trace();

  void write_sol() const;

  inline double get_obj_value() const;

  inline bool is_feasible() const;

  inline const std::vector<double>& get_solution() const;

  // Copies the best solution and its objective value, and returns whether there is one. Unlike
  // is_feasible() and get_solution(), this can be called while another thread is searching.
  inline bool copy_best_solution(std::vector<double>& p_solution,
                                 double& p_obj_value) const;

  void terminate() noexcept;

  void set_sol_path(const std::string& p_sol_path);

  void set_random_seed(uint32_t p_seed);

  void set_opt_tolerance(double p_value) noexcept;

  void set_start_cbk(Start_Cbk p_start_cbk, void* p_user_data = nullptr);

  void set_start_method(const std::string& p_start_name);

  void set_restart_cbk(Restart_Cbk p_restart_cbk,
                       void* p_user_data = nullptr);

  void set_restart_method(const std::string& p_restart_name);

  void set_restart_step(size_t p_restart_step);

  void set_weight_cbk(Weight_Cbk p_weight_cbk,
                      void* p_user_data = nullptr);

  void set_weight_method(const std::string& p_method_name);

  void set_weight_smooth_probability(size_t p_weight_smooth_prob);

  void set_lift_scoring_method(const std::string& p_method_name);

  void set_neighbor_scoring_method(const std::string& p_method_name);

  void set_lift_scoring_cbk(Lift_Scoring_Cbk p_cbk,
                            void* p_user_data = nullptr);

  void set_neighbor_scoring_cbk(Neighbor_Scoring_Cbk p_cbk,
                                void* p_user_data = nullptr);

  void set_bms_unsat_con(size_t p_value);

  void set_bms_mtm_unsat_op(size_t p_value);

  void set_bms_sat_con(size_t p_value);

  void set_bms_mtm_sat_op(size_t p_value);

  void set_bms_flip_op(size_t p_value);

  void set_bms_easy_op(size_t p_value);

  void set_bms_random_op(size_t p_value);

  void clear_neighbor_list();

  void add_neighbor(const std::string& p_neighbor_name,
                    size_t p_bms_con,
                    size_t p_bms_op);

  void add_custom_neighbor(const std::string& p_neighbor_name,
                           Neighbor_Cbk p_neighbor_cbk,
                           void* p_user_data = nullptr);

  void reset_default_neighbor_list();

  void set_tabu_base(size_t p_value);

  void set_activity_period(size_t p_value);

  void set_tabu_variation(size_t p_value);

  void set_break_eq_feas(bool p_break_eq_feas);
};

template <typename Activity>
inline bool Local_Search::con_sat(size_t p_con_idx,
                                  Activity p_activity) const
{
  const Activity gap =
      p_activity - static_cast<Activity>(m_con_constant[p_con_idx]);
  const Activity tolerance =
      static_cast<Activity>(m_model_manager->feas_tolerance());
  if (m_con_is_equality[p_con_idx])
    return std::fabs(gap) <= tolerance;
  return gap <= tolerance;
}

inline void Local_Search::insert_unsat(size_t p_con_idx)
{
  assert(m_con_pos_in_unsat_idxs[p_con_idx] == SIZE_MAX);
  m_con_pos_in_unsat_idxs[p_con_idx] = m_con_unsat_idxs.size();
  m_con_unsat_idxs.push_back(p_con_idx);
}

inline void Local_Search::delete_unsat(size_t p_con_idx)
{
  assert(m_con_pos_in_unsat_idxs[p_con_idx] != SIZE_MAX);
  size_t pos = m_con_pos_in_unsat_idxs[p_con_idx];
  size_t last_con_idx = m_con_unsat_idxs.back();
  m_con_unsat_idxs[pos] = last_con_idx;
  m_con_pos_in_unsat_idxs[last_con_idx] = pos;
  m_con_unsat_idxs.pop_back();
  m_con_pos_in_unsat_idxs[p_con_idx] = SIZE_MAX;
}

inline void Local_Search::insert_sat(size_t p_con_idx)
{
  assert(m_con_pos_in_sat_idxs[p_con_idx] == SIZE_MAX);
  m_con_pos_in_sat_idxs[p_con_idx] = m_con_sat_idxs.size();
  m_con_sat_idxs.push_back(p_con_idx);
}

inline void Local_Search::delete_sat(size_t p_con_idx)
{
  assert(m_con_pos_in_sat_idxs[p_con_idx] != SIZE_MAX);
  size_t pos = m_con_pos_in_sat_idxs[p_con_idx];
  size_t last_con_idx = m_con_sat_idxs.back();
  m_con_sat_idxs[pos] = last_con_idx;
  m_con_pos_in_sat_idxs[last_con_idx] = pos;
  m_con_sat_idxs.pop_back();
  m_con_pos_in_sat_idxs[p_con_idx] = SIZE_MAX;
}

inline void Local_Search::mark_activity_dirty(size_t p_con_idx)
{
  if (m_con_activity_is_dirty[p_con_idx])
    return;
  m_con_activity_is_dirty[p_con_idx] = 1;
  m_dirty_con_idxs.push_back(p_con_idx);
  m_activity_dirty = true;
}

inline void Local_Search::update_best_solution()
{
  assert(m_var_best_value.size() == m_var_num);
  assert(m_var_current_value.size() == m_var_num);
  m_last_improve_step = m_cur_step;
  std::lock_guard<std::mutex> lock(m_best_mutex);
  m_is_found_feasible = true;
  memcpy(m_var_best_value.data(),
         m_var_current_value.data(),
         m_var_num * sizeof(double));
  m_best_obj = m_con_activity[0];
  m_con_constant[0] = m_best_obj - m_readonly_ctx.m_opt_tolerance;
  if (m_index.is_active())
    m_index.set_objective_constant(m_con_constant[0]);
  m_current_obj_breakthrough = false;
  publish_best_obj();
}

inline void Local_Search::publish_best_obj()
{
  const double objective = m_model_manager->is_min() *
                           (m_best_obj + m_model_manager->obj_offset());
  m_logged_obj_value.store(objective, std::memory_order_relaxed);
  m_incumbent_trace.record(objective);
}

inline double Local_Search::get_obj_value() const
{
  return m_logged_obj_value.load(std::memory_order_relaxed);
}

inline bool Local_Search::is_feasible() const
{
  return m_is_found_feasible;
}

inline const std::vector<double>& Local_Search::get_solution() const
{
  return m_var_best_value;
}

inline bool Local_Search::copy_best_solution(std::vector<double>& p_solution,
                                             double& p_obj_value) const
{
  std::lock_guard<std::mutex> lock(m_best_mutex);
  if (!m_is_found_feasible)
    return false;
  p_solution = m_var_best_value;
  p_obj_value = get_obj_value();
  return true;
}

inline void Local_Search::reset_op(bool p_require_positive)
{
  ++m_binary_op_stamp_token;
  if (m_binary_op_stamp_token == 0)
  {
    std::fill(m_binary_op_stamp.begin(), m_binary_op_stamp.end(), 0);
    m_binary_op_stamp_token = 1;
  }
  m_best_lift_score =
      p_require_positive ? 0 : std::numeric_limits<double>::lowest();
  m_best_neighbor_score =
      p_require_positive ? 0 : std::numeric_limits<long>::min();
  m_best_neighbor_subscore = std::numeric_limits<long>::min();
  m_best_var_idx = SIZE_MAX;
  m_best_delta = 0;
  m_best_age = SIZE_MAX;
}
