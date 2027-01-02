/*=====================================================================================

    Filename:     search_index.cpp

    Description:  Packed search state with the scores of all binary moves

=====================================================================================*/

#include "../model_data/Model_Con.h"
#include "../model_data/Model_Var.h"
#include "search_index.h"
#include <algorithm>
#include <cassert>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <vector>

void Search_Index::append(std::vector<Term>& p_terms,
                          Column& p_column,
                          const Term& p_term)
{
  if (p_column.size == p_column.capacity)
  {
    const size_t begin = p_terms.size();
    p_column.capacity = 2 * p_column.size + 2;
    p_terms.resize(begin + p_column.capacity);
    std::copy_n(p_terms.begin() +
                    static_cast<std::ptrdiff_t>(p_column.begin),
                p_column.size,
                p_terms.begin() + static_cast<std::ptrdiff_t>(begin));
    p_column.begin = begin;
  }
  p_terms[p_column.begin + p_column.size] = p_term;
  ++p_column.size;
}

Search_Index::Con Search_Index::make_con(const Model_Con& p_con) const
{
  const uint64_t sign = uint64_t{1} << 63;
  return {0, p_con.rhs(), 1, p_con.is_equality() ? ~sign : ~uint64_t{0}};
}

Search_Index::Row Search_Index::make_row(const Model_Con& p_con) const
{
  Row row{p_con.coeff_set().data(),
          p_con.var_idx_set().data(),
          p_con.term_num(),
          0,
          p_con.term_num() > k_direct_row_size,
          true};
  for (size_t term_idx = 0; term_idx < row.size; ++term_idx)
    row.reach = std::max(row.reach, std::fabs(row.coeffs[term_idx]));
  for (size_t term_idx = 0; term_idx < row.size; ++term_idx)
    row.uniform &= std::fabs(row.coeffs[term_idx]) == row.reach;
  return row;
}

Search_Index::Var
Search_Index::make_var(const Model_Manager& p_model_manager,
                       size_t p_var_idx) const
{
  Var var{};
  var.binary = p_model_manager.var(p_var_idx).type() == Var_Type::binary;
  const size_t obj_idx = p_model_manager.var_id_to_obj_idx(p_var_idx);
  var.in_objective = obj_idx != SIZE_MAX;
  if (var.in_objective)
    var.obj_coeff = p_model_manager.obj().coeff(obj_idx);
  var.is_unused = p_model_manager.var(p_var_idx).term_num() == 0;
  return var;
}

void Search_Index::build(const Model_Manager& p_model_manager)
{
  const size_t var_num = p_model_manager.var_num();
  const size_t con_num = p_model_manager.con_num();
  m_active = true;
  m_tolerance = p_model_manager.feas_tolerance();
  m_cons.clear();
  m_rows.clear();
  m_vars.clear();
  m_cons.reserve(con_num);
  m_rows.reserve(con_num);
  m_vars.reserve(var_num);
  for (size_t con_idx = 0; con_idx < con_num; ++con_idx)
  {
    m_cons.push_back(make_con(p_model_manager.con(con_idx)));
    m_rows.push_back(make_row(p_model_manager.con(con_idx)));
  }
  m_rows[0].direct = true;
  m_open_terms.assign((m_rows[0].size + 63) / 64, 0);
  m_model_cons = &p_model_manager.con(0);
  m_columns.assign(var_num, {});
  m_direct_columns.assign(var_num, {});
  m_terms.clear();
  m_direct_terms.clear();
  size_t term_num = 0;
  for (size_t var_idx = 0; var_idx < var_num; ++var_idx)
    term_num += p_model_manager.var(var_idx).term_num();
  m_terms.reserve(term_num);
  for (size_t var_idx = 0; var_idx < var_num; ++var_idx)
  {
    const auto& model_var = p_model_manager.var(var_idx);
    m_vars.push_back(make_var(p_model_manager, var_idx));
    Column& column = m_columns[var_idx];
    Column& direct = m_direct_columns[var_idx];
    column.begin = m_terms.size();
    direct.begin = m_direct_terms.size();
    for (size_t term_idx = 0; term_idx < model_var.term_num(); ++term_idx)
    {
      const size_t con_idx = model_var.con_idx(term_idx);
      if (con_idx == 0)
        continue;
      const Term term{p_model_manager.con(con_idx).coeff(
                          model_var.pos_in_con(term_idx)),
                      con_idx};
      m_terms.push_back(term);
      if (m_vars[var_idx].binary && m_rows[con_idx].direct)
        m_direct_terms.push_back(term);
    }
    column.size = static_cast<uint32_t>(m_terms.size() - column.begin);
    column.capacity = column.size;
    direct.size =
        static_cast<uint32_t>(m_direct_terms.size() - direct.begin);
    direct.capacity = direct.size;
  }
}

void Search_Index::refresh(const std::vector<double>& p_var_value,
                           const std::vector<size_t>& p_var_allow_inc_step,
                           const std::vector<size_t>& p_var_allow_dec_step,
                           const std::vector<size_t>& p_var_last_inc_step,
                           const std::vector<size_t>& p_var_last_dec_step,
                           const std::vector<double>& p_con_activity,
                           const std::vector<double>& p_con_constant,
                           const std::vector<size_t>& p_con_weight)
{
  assert(m_active);
  m_rise = 0;
  for (size_t var_idx = 0; var_idx < m_vars.size(); ++var_idx)
  {
    Var& var = m_vars[var_idx];
    var.value = p_var_value[var_idx];
    var.allow_inc_step = p_var_allow_inc_step[var_idx];
    var.allow_dec_step = p_var_allow_dec_step[var_idx];
    var.last_step = std::max(p_var_last_inc_step[var_idx],
                             p_var_last_dec_step[var_idx]);
    var.score = 0;
    var.violated_score = 0;
  }
  for (size_t con_idx = 0; con_idx < m_cons.size(); ++con_idx)
  {
    Con& con = m_cons[con_idx];
    con.activity = p_con_activity[con_idx];
    con.constant = p_con_constant[con_idx];
    con.weight = static_cast<int64_t>(p_con_weight[con_idx]);
    add_parts(
        con_idx, con.weight, is_satisfied(con, con.activity) ? 0 : 1);
  }
}

void Search_Index::add_parts(size_t p_con_idx,
                             int64_t p_factor,
                             int64_t p_violated)
{
  const Con& con = m_cons[p_con_idx];
  const Row& row = m_rows[p_con_idx];
  if (row.direct)
    return;
  if (p_violated == 0 && !is_equality(con) &&
      (con.activity + row.reach) - con.constant <= m_tolerance)
    return; // satisfied whatever flips
  for (size_t term_idx = 0; term_idx < row.size; ++term_idx)
  {
    Var& var = m_vars[row.var_idxs[term_idx]];
    if (!var.binary)
      continue;
    const int64_t var_part = part(
        con, con.activity, row.coeffs[term_idx] * (1 - 2 * var.value));
    var.score += var_part * p_factor;
    var.violated_score += var_part * p_violated;
  }
}

void Search_Index::add_variable(const Model_Manager& p_model_manager,
                                double p_value)
{
  assert(m_active);
  m_vars.push_back(make_var(p_model_manager, m_vars.size()));
  m_vars.back().value = p_value;
  m_columns.emplace_back();
  m_direct_columns.emplace_back();
}

void Search_Index::add_constraint(const Model_Manager& p_model_manager,
                                  double p_activity)
{
  assert(m_active);
  const size_t con_idx = m_cons.size();
  const auto& model_con = p_model_manager.con(con_idx);
  m_cons.push_back(make_con(model_con));
  Con& con = m_cons.back();
  con.activity = p_activity;
  m_rows.push_back(make_row(model_con));
  if (m_model_cons != &p_model_manager.con(0))
  {
    m_model_cons = &p_model_manager.con(0);
    for (size_t idx = 0; idx < con_idx; ++idx)
    {
      m_rows[idx].coeffs = p_model_manager.con(idx).coeff_set().data();
      m_rows[idx].var_idxs = p_model_manager.con(idx).var_idx_set().data();
    }
  }
  const Row& row = m_rows.back();
  for (size_t term_idx = 0; term_idx < row.size; ++term_idx)
  {
    const size_t var_idx = row.var_idxs[term_idx];
    const Term term{row.coeffs[term_idx], con_idx};
    append(m_terms, m_columns[var_idx], term);
    m_vars[var_idx].is_unused = false;
    if (row.direct && m_vars[var_idx].binary)
      append(m_direct_terms, m_direct_columns[var_idx], term);
  }
  const bool satisfied = is_satisfied(con, con.activity);
  add_parts(con_idx, satisfied ? 1 : 1 - m_rise, satisfied ? 0 : 1);
}

bool Search_Index::is_unchanged(const Con& p_con,
                                const Row& p_row,
                                double p_old_activity,
                                double p_new_activity) const
{
  const double low = std::min(p_old_activity, p_new_activity);
  const double high = std::max(p_old_activity, p_new_activity);
  // Too far above the bound for any flip to reach it, before and after.
  if ((low - p_row.reach) - p_con.constant > m_tolerance)
    return true;
  const double highest = (high + p_row.reach) - p_con.constant;
  // Satisfied whatever flips, or an equality too far below its bound.
  return is_equality(p_con) ? highest < -m_tolerance
                            : highest <= m_tolerance;
}

void Search_Index::change_activity(size_t p_con_idx, double p_activity)
{
  Con& con = m_cons[p_con_idx];
  const Row& row = m_rows[p_con_idx];
  const double old_activity = con.activity;
  con.activity = p_activity;
  if (row.direct || is_unchanged(con, row, old_activity, p_activity))
    return;
  const int64_t old_violated = !is_satisfied(con, old_activity);
  const int64_t new_violated = !is_satisfied(con, p_activity);
  const int64_t old_weight = con.weight - m_rise * old_violated;
  const int64_t new_weight = con.weight - m_rise * new_violated;
  if (row.uniform)
  {
    // By whether the flip lowers the activity.
    int64_t change[2];
    int64_t violated_change[2];
    for (const bool lowers : {false, true})
    {
      const double step = lowers ? -row.reach : row.reach;
      const int64_t old_part = part(con, old_activity, step);
      const int64_t new_part = part(con, p_activity, step);
      change[lowers] = new_part * new_weight - old_part * old_weight;
      violated_change[lowers] =
          new_part * new_violated - old_part * old_violated;
    }
    for (size_t term_idx = 0; term_idx < row.size; ++term_idx)
    {
      Var& var = m_vars[row.var_idxs[term_idx]];
      const bool lowers = (row.coeffs[term_idx] < 0) != (var.value != 0);
      var.score += change[lowers];
      var.violated_score += violated_change[lowers];
    }
    return;
  }
  for (size_t term_idx = 0; term_idx < row.size; ++term_idx)
  {
    Var& var = m_vars[row.var_idxs[term_idx]];
    const double step = row.coeffs[term_idx] * (1 - 2 * var.value);
    const int64_t old_part = part(con, old_activity, step);
    const int64_t new_part = part(con, p_activity, step);
    var.score += new_part * new_weight - old_part * old_weight;
    var.violated_score +=
        new_part * new_violated - old_part * old_violated;
  }
}

void Search_Index::compute_score(size_t p_var_idx)
{
  Var& var = m_vars[p_var_idx];
  var.score = 0;
  var.violated_score = 0;
  for (const Term& term : column(p_var_idx))
  {
    if (m_rows[term.con_idx].direct)
      continue;
    const Con& con = m_cons[term.con_idx];
    const int64_t violated = !is_satisfied(con, con.activity);
    const int64_t var_part =
        part(con, con.activity, term.coeff * (1 - 2 * var.value));
    var.score += var_part * (con.weight - m_rise * violated);
    var.violated_score += var_part * violated;
  }
}

void Search_Index::finish_move(size_t p_var_idx, double p_value)
{
  Var& var = m_vars[p_var_idx];
  var.value = p_value;
  if (var.binary)
    compute_score(p_var_idx);
}

void Search_Index::lower_weight(size_t p_con_idx)
{
  assert(is_satisfied(m_cons[p_con_idx], m_cons[p_con_idx].activity));
  --m_cons[p_con_idx].weight;
  add_parts(p_con_idx, -1, 0);
}

bool Search_Index::verify() const
{
  Search_Index other = *this;
  for (size_t var_idx = 0; var_idx < m_vars.size(); ++var_idx)
  {
    if (!m_vars[var_idx].binary)
      continue;
    other.compute_score(var_idx);
    if (other.m_vars[var_idx].score != m_vars[var_idx].score ||
        other.m_vars[var_idx].violated_score !=
            m_vars[var_idx].violated_score)
      return false;
  }
  return true;
}
