/*=====================================================================================

    Filename:     neighbor.h

    Description:  Search neighbor mechanisms interface
        Version:  2.0

    Author:       Peng Lin, peng.lin.csor@gmail.com

    Organization: Shaowei Cai Group

=====================================================================================*/

#pragma once

#include "../../model_data/Model_Manager.h"
#include "../context/context.h"
#include "../search_index.h"
#include <functional>
#include <random>
#include <string>
#include <utility>
#include <vector>

class Neighbor
{
public:
  class Neighbor_Ctx
  {
  public:
    Neighbor_Ctx(const Readonly_Ctx& p_shared,
                 std::vector<size_t>& p_op_var_idxs,
                 std::vector<double>& p_op_var_deltas,
                 size_t& p_op_size,
                 std::mt19937& p_rng);

    Neighbor_Ctx(const Neighbor_Ctx&) = delete;

    Neighbor_Ctx& operator=(const Neighbor_Ctx&) = delete;

    const Readonly_Ctx& m_shared;

    std::vector<size_t>& m_op_var_idxs;

    std::vector<double>& m_op_var_deltas;

    size_t& m_op_size;

    std::mt19937& m_rng;

    void clear_ops();

    void set_single_op(size_t p_var_idx, double p_delta);

    void append_op(size_t p_var_idx, double p_delta);
  };

  using Neighbor_Cbk = std::function<void(Neighbor_Ctx&, void*)>;

  Neighbor(const std::string& p_neighbor_name,
           size_t p_bms_con,
           size_t p_bms_op);

  Neighbor(const std::string& p_neighbor_name,
           Neighbor_Cbk p_neighbor_cbk,
           void* p_user_data = nullptr);

  void set_cbk(Neighbor_Cbk p_neighbor_cbk, void* p_user_data = nullptr);

  void explore(Neighbor_Ctx& p_ctx);

  inline bool is_user_defined() const;

private:
  enum class Strategy
  {
    unsat_mtm_bm,
    sat_mtm,
    flip,
    easy,
    unsat_mtm_bm_random,
    user_defined,
  };

  Strategy m_strategy;

  Neighbor_Cbk m_neighbor_cbk;

  void* m_user_data;

  size_t m_bms_con;

  size_t m_bms_op;

  // Scratch of sample_idxs. Not static: several searches can run in one process, each on its own thread.
  std::vector<size_t> m_bms_idxs;

  std::vector<size_t> m_sampled_idxs;

  // Scratch of append_tight_ops.
  std::vector<size_t> m_tight_var_idxs;

  std::vector<double> m_tight_deltas;

  // The identity, except while sample_idxs runs.
  std::vector<size_t> m_remap;

  void explore_unsat_mtm_bm(Neighbor_Ctx& p_ctx);

  void explore_sat_mtm(Neighbor_Ctx& p_ctx);

  void explore_flip(Neighbor_Ctx& p_ctx);

  void explore_easy(Neighbor_Ctx& p_ctx);

  void explore_unsat_random_bm(Neighbor_Ctx& p_ctx);

  inline const std::vector<size_t>&
  sample_idxs(const std::vector<size_t>& p_source_idxs,
              size_t p_max_sample,
              size_t& p_final_size,
              Neighbor_Ctx& p_ctx);

  static double inequality_mixed_tight_operation(size_t p_con_idx,
                                                 size_t p_term_idx,
                                                 size_t p_var_idx,
                                                 Neighbor_Ctx& p_ctx);

  static double equality_mixed_tight_operation(size_t p_con_idx,
                                               size_t p_term_idx,
                                               size_t p_var_idx,
                                               Neighbor_Ctx& p_ctx);

  // Appends the tight moves of a constraint's (or the objective's)
  // variables that are not tabu, in their order, from the index.
  enum class Tabu
  {
    tenure,
    latest,
  };

  template <Tabu Rule>
  void append_tight_ops(Neighbor_Ctx& p_ctx, size_t p_con_idx);

  static double breakthrough_operation(size_t p_term_idx,
                                       size_t p_var_idx,
                                       Neighbor_Ctx& p_ctx);

  static size_t sample_op(size_t p_max_ops,
                          std::vector<size_t>& p_op_var_idxs,
                          std::vector<double>& p_op_var_deltas,
                          Neighbor_Ctx& p_ctx);

  static void append_nonzero_op(Neighbor_Ctx& p_ctx,
                                size_t p_var_idx,
                                double p_delta);

  static bool tabu(Neighbor_Ctx& p_ctx, size_t p_var_idx, double p_delta);

  static bool
  tabu_latest(Neighbor_Ctx& p_ctx, size_t p_var_idx, double p_delta);
};

inline bool Neighbor::is_user_defined() const
{
  return m_strategy == Strategy::user_defined;
}

inline void Neighbor::append_nonzero_op(Neighbor_Ctx& p_ctx,
                                        size_t p_var_idx,
                                        double p_delta)
{
  if (is_effectively_zero(
          p_delta, p_ctx.m_shared.m_model_manager.zero_tolerance()))
    return;
  p_ctx.m_op_var_idxs.push_back(p_var_idx);
  p_ctx.m_op_var_deltas.push_back(p_delta);
}

inline size_t Neighbor::sample_op(size_t p_max_ops,
                                  std::vector<size_t>& p_op_var_idxs,
                                  std::vector<double>& p_op_var_deltas,
                                  Neighbor_Ctx& p_ctx)
{
  size_t available = p_op_var_idxs.size();
  if (available == 0 || p_max_ops == 0)
    return 0;
  if (available <= p_max_ops)
    return available;
  for (size_t base_idx = 0; base_idx < p_max_ops; ++base_idx)
  {
    size_t remaining = available - base_idx;
    std::uniform_int_distribution<size_t> dist(0, remaining - 1);
    size_t random_idx = dist(p_ctx.m_rng) + base_idx;
    std::swap(p_op_var_idxs[random_idx], p_op_var_idxs[base_idx]);
    std::swap(p_op_var_deltas[random_idx], p_op_var_deltas[base_idx]);
  }
  return p_max_ops;
}

inline const std::vector<size_t>&
Neighbor::sample_idxs(const std::vector<size_t>& p_source_idxs,
                      size_t p_max_sample,
                      size_t& p_final_size,
                      Neighbor_Ctx& p_ctx)
{
  p_final_size = p_source_idxs.size();
  if (p_final_size <= p_max_sample)
    return p_source_idxs;
  p_final_size = p_max_sample;
  m_bms_idxs.clear();
  size_t available = p_source_idxs.size();
  while (m_remap.size() < available)
    m_remap.push_back(m_remap.size());
  for (size_t sample_idx = 0; sample_idx < p_max_sample; ++sample_idx)
  {
    std::uniform_int_distribution<size_t> dist(0, available - 1);
    size_t random_idx = dist(p_ctx.m_rng);
    m_bms_idxs.push_back(random_idx);
    const size_t actual_idx = m_remap[random_idx];
    --available;
    m_remap[random_idx] = m_remap[available];
    m_sampled_idxs.push_back(p_source_idxs[actual_idx]);
  }
  for (const size_t idx : m_bms_idxs)
    m_remap[idx] = idx;
  m_bms_idxs.swap(m_sampled_idxs);
  m_sampled_idxs.clear();
  return m_bms_idxs;
}

inline bool
Neighbor::tabu(Neighbor_Ctx& p_ctx, size_t p_var_idx, double p_delta)
{
  if (p_delta < 0 && p_ctx.m_shared.m_cur_step <
                         p_ctx.m_shared.m_var_allow_dec_step[p_var_idx])
    return true;
  if (p_delta > 0 && p_ctx.m_shared.m_cur_step <
                         p_ctx.m_shared.m_var_allow_inc_step[p_var_idx])
    return true;
  return false;
}

inline bool Neighbor::tabu_latest(Neighbor_Ctx& p_ctx,
                                  size_t p_var_idx,
                                  double p_delta)
{
  if (p_delta < 0 && p_ctx.m_shared.m_cur_step ==
                         p_ctx.m_shared.m_var_last_inc_step[p_var_idx] + 1)
    return true;
  if (p_delta > 0 && p_ctx.m_shared.m_cur_step ==
                         p_ctx.m_shared.m_var_last_dec_step[p_var_idx] + 1)
    return true;
  return false;
}
