/*=====================================================================================

    Filename:     lift_move.cpp

    Description:
        Version:  2.0

    Author:       Peng Lin, peng.lin.csor@gmail.com

    Organization: Shaowei Cai Group

=====================================================================================*/

#include "../../utils/global_defs.h"
#include "../Local_Search.h"
#include <cmath>
#include <cstddef>


bool Local_Search::lift_move()
{
  const bool validate_selected_move = m_scoring.has_lift_callback();
  // With integral costs, a move that gains nothing never stands in the way
  // of one that does.
  const bool only_open_terms = m_index.is_active() &&
                               m_scoring.ignores_useless_lifts() &&
                               m_readonly_ctx.m_opt_tolerance < 1;
  auto evaluate_open_lift_moves = [this](bool p_recompute_deltas)
  {
    const auto& model_obj = m_model_manager->obj();
    if (p_recompute_deltas)
      std::fill(m_var_lift_delta.begin(), m_var_lift_delta.end(), 0.0);
    m_index.for_each_open_term(
        [&](size_t p_term_idx)
        {
          const size_t var_idx = model_obj.var_idx(p_term_idx);
          double& delta = m_var_lift_delta[p_term_idx];
          if (p_recompute_deltas)
            delta = lift_move_operation(p_term_idx, var_idx);
          if (delta != 0)
            m_scoring.score_lift(m_lift_ctx, var_idx, delta);
        });
  };
  auto evaluate_lift_moves = [this](bool p_recompute_deltas)
  {
    const auto& model_obj = m_model_manager->obj();
    if (p_recompute_deltas)
    {
      for (size_t term_idx = 0; term_idx < m_obj_var_num; ++term_idx)
      {
        const size_t var_idx = model_obj.var_idx(term_idx);
        m_var_lift_delta[term_idx] =
            lift_move_operation(term_idx, var_idx);
      }
    }
    for (size_t term_idx = 0; term_idx < m_obj_var_num; ++term_idx)
    {
      m_scoring.score_lift(m_lift_ctx,
                           model_obj.var_idx(term_idx),
                           m_var_lift_delta[term_idx]);
    }
  };
  auto apply_best_lift_move = [this, validate_selected_move]()
  {
    if (m_best_var_idx == SIZE_MAX || m_best_delta == 0.0)
      return false;
    if (validate_selected_move)
      apply_checked_move(
          m_best_var_idx, m_best_delta, "selected lift move");
    else
      apply_move(m_best_var_idx, m_best_delta);
    return true;
  };

  reset_op(true);
  m_strict_feas = true;
  if (only_open_terms)
    evaluate_open_lift_moves(!m_is_keep_feas);
  else
    evaluate_lift_moves(!m_is_keep_feas);
  if (apply_best_lift_move())
  {
    size_t obj_term_idx =
        m_model_manager->var_id_to_obj_idx(m_best_var_idx);
    if (obj_term_idx != SIZE_MAX)
      m_var_lift_delta[obj_term_idx] =
          lift_move_operation(obj_term_idx, m_best_var_idx);
    m_is_keep_feas = true;
    if (m_index.is_active())
    {
      update_lift_deltas_around(m_best_var_idx);
      return true;
    }
    m_feas_touch_vars.clear();
    auto& best_model_var = m_model_manager->var(m_best_var_idx);
    for (auto con_idx : best_model_var.con_idx_set())
    {
      if (con_idx == 0)
        continue;
      auto& model_con = m_model_manager->con(con_idx);
      for (auto var_idx : model_con.var_idx_set())
        m_feas_touch_vars.insert(var_idx);
    }
    for (auto var_idx : m_feas_touch_vars)
    {
      size_t touched_obj_term_idx =
          m_model_manager->var_id_to_obj_idx(var_idx);
      if (touched_obj_term_idx == SIZE_MAX)
        continue;
      m_var_lift_delta[touched_obj_term_idx] =
          lift_move_operation(touched_obj_term_idx, var_idx);
    }
    return true;
  }
  if (m_break_eq_feas)
  {
    m_is_keep_feas = false;
    m_strict_feas = false;
    evaluate_lift_moves(true);
    apply_best_lift_move();
    return false;
  }
  m_is_keep_feas = false;
  return false;
}

void Local_Search::update_lift_deltas_around(size_t p_var_idx)
{
  // A stamp of its own, as the best move is chosen already.
  reset_op(true);
  const uint32_t stamp = m_binary_op_stamp_token;
  for (const Search_Index::Term& term : m_index.column(p_var_idx))
  {
    const Search_Index::Row& row = m_index.row(term.con_idx);
    for (size_t term_idx = 0; term_idx < row.size; ++term_idx)
    {
      const size_t var_idx = row.var_idxs[term_idx];
      Search_Index::Var& var = m_index.var(var_idx);
      if (!var.in_objective || var.stamp == stamp)
        continue;
      var.stamp = stamp;
      const size_t obj_term_idx =
          m_model_manager->var_id_to_obj_idx(var_idx);
      m_var_lift_delta[obj_term_idx] =
          lift_move_operation(obj_term_idx, var_idx);
    }
  }
}

double Local_Search::lift_flip_operation(size_t p_var_idx) const
{
  const Search_Index::Var& var = m_index.var(p_var_idx);
  const double target = m_var_obj_cost[p_var_idx] > 0 ? 0 : 1;
  const double delta = target - var.value;
  if (delta == 0)
    return 0;
  // All constraints are satisfied, so that a flip gains nothing in any,
  // and loses something where it breaks one that has a weight.
  if (m_index.flip_score(p_var_idx) < 0)
    return 0;
  for (const Search_Index::Term& term : m_index.column(p_var_idx))
  {
    if (is_effectively_zero(term.coeff, m_model_manager->zero_tolerance()))
      continue;
    const Search_Index::Con& con = m_index.con(term.con_idx);
    const double step = term.coeff * delta;
    if (Search_Index::is_equality(con) ||
        (step > 0 && con.activity - con.constant > -step))
      return 0;
  }
  return delta;
}

double Local_Search::lift_move_operation(size_t p_term_idx,
                                         size_t p_var_idx)
{
  if (m_index.is_active() && m_strict_feas &&
      m_index.var(p_var_idx).binary)
    return lift_flip_operation(p_var_idx);
  auto& model_var = m_model_manager->var(p_var_idx);
  m_var_LB_feas_delta[p_term_idx] =
      model_var.lower_bound() - m_var_current_value[p_var_idx];
  m_var_UB_feas_delta[p_term_idx] =
      model_var.upper_bound() - m_var_current_value[p_var_idx];
  for (size_t var_term_idx = 0; var_term_idx < model_var.term_num();
       ++var_term_idx)
  {
    size_t con_idx = model_var.con_idx(var_term_idx);
    auto& model_con = m_model_manager->con(con_idx);
    size_t pos_in_con = model_var.pos_in_con(var_term_idx);
    double coeff = model_con.coeff(pos_in_con);
    if (is_effectively_zero(coeff, m_model_manager->zero_tolerance()))
      continue;
    if (con_idx == 0)
      continue;
    long double ld_gap =
        static_cast<long double>(m_con_activity[con_idx]) -
        static_cast<long double>(m_con_constant[con_idx]);
    double gap = static_cast<double>(ld_gap);
    long double ld_delta = -(ld_gap / static_cast<long double>(coeff));
    double delta = static_cast<double>(ld_delta);
    if (m_con_is_equality[con_idx])
    {
      if (m_strict_feas)
      {
        m_var_LB_feas_delta[p_term_idx] = 0;
        m_var_UB_feas_delta[p_term_idx] = 0;
      }
    }
    else
    {
      if (gap >= 0)
      {
        if (coeff > 0)
          m_var_UB_feas_delta[p_term_idx] = 0;
        else
          m_var_LB_feas_delta[p_term_idx] = 0;
      }
      else
      {
        if (coeff > 0)
        {
          if (!model_var.is_real())
            delta = std::floor(delta);
          if (delta < m_var_UB_feas_delta[p_term_idx])
            m_var_UB_feas_delta[p_term_idx] = delta;
        }
        else if (coeff < 0)
        {
          if (!model_var.is_real())
            delta = std::ceil(delta);
          if (delta > m_var_LB_feas_delta[p_term_idx])
            m_var_LB_feas_delta[p_term_idx] = delta;
        }
      }
    }
    if (m_var_LB_feas_delta[p_term_idx] >= m_var_UB_feas_delta[p_term_idx])
      break;
  }
  double candidate_delta = (m_var_obj_cost[p_var_idx] > 0)
                               ? m_var_LB_feas_delta[p_term_idx]
                               : m_var_UB_feas_delta[p_term_idx];
  return candidate_delta;
}
