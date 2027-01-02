/*=====================================================================================

    Filename:     search_index.h

    Description:  Packed search state with the scores of all binary moves

=====================================================================================*/

#pragma once
#include "../model_data/Model_Manager.h"
#include <bit>
#include <cstddef>
#include <cstdint>
#include <vector>

// What the inner loops of the search read, in one record per constraint
// and one per variable instead of in many arrays, and the scores of
// flipping each binary variable. The search changes few constraints per
// step but compares up to thousands of moves, so that it is much cheaper
// to keep their scores up to date than to compute them from the columns.
//
// A score is a sum over the constraints of the variable, and a
// constraint's part only depends on its weight, its activity and the
// variable's coefficient and value. When the activity of a constraint
// changes, the parts of its other variables are updated, unless none can
// have changed because the constraint stays far from its bound. Increasing
// the weights of all violated constraints takes no update at all: each
// variable has a second sum over just its violated constraints, of parts
// without weights, and m_rise counts the increases that apply to it.
// Constraints with many variables are left out of the sums
// ("direct" ones), and looked at when a score is asked for.
//
// This works on exact activities only, and not when a user's callback sets
// the weights or the scores. The index is inactive then, and the search
// reads the ordinary arrays, which are kept up to date in both cases. All
// sums are integers, so the scores are the same either way.
class Search_Index
{
public:
  struct Con
  {
    double activity;

    double constant;

    int64_t weight;

    // Clears the sign of an equality's gap.
    uint64_t gap_mask;
  };

  struct alignas(64) Var
  {
    double value;

    size_t allow_inc_step;

    size_t allow_dec_step;

    size_t last_step;

    // The score of flipping this binary variable: over the constraints
    // that are not direct, with the weights of the violated ones lowered
    // by m_rise.
    int64_t score;

    // The same over the violated ones only, without weights.
    int64_t violated_score;

    double obj_coeff;

    uint32_t stamp;

    bool binary;

    bool in_objective;

    // In no constraint and not in the objective.
    bool is_unused;
  };

  struct Term
  {
    double coeff;

    size_t con_idx;
  };

  struct Row
  {
    const double* coeffs;

    const size_t* var_idxs;

    size_t size;

    // The largest change of the activity by a flip.
    double reach;

    bool direct;

    // All coefficients have the absolute value `reach`.
    bool uniform;
  };

  struct Term_Span
  {
    const Term* first;

    const Term* last;

    const Term* begin() const
    {
      return first;
    }

    const Term* end() const
    {
      return last;
    }
  };

  // Constraints with more variables than this are direct.
  static constexpr size_t k_direct_row_size = 3000;

  bool is_active() const
  {
    return m_active;
  }

  static bool is_active(const Search_Index* p_index)
  {
    return p_index != nullptr && p_index->m_active;
  }

  void deactivate()
  {
    m_active = false;
  }

  // Set up for the model and the given state of the search.
  void build(const Model_Manager& p_model_manager);

  // Take over the whole state of the search, and compute all scores.
  void refresh(const std::vector<double>& p_var_value,
               const std::vector<size_t>& p_var_allow_inc_step,
               const std::vector<size_t>& p_var_allow_dec_step,
               const std::vector<size_t>& p_var_last_inc_step,
               const std::vector<size_t>& p_var_last_dec_step,
               const std::vector<double>& p_con_activity,
               const std::vector<double>& p_con_constant,
               const std::vector<size_t>& p_con_weight);

  // The model got another variable, which is in no constraint yet.
  void add_variable(const Model_Manager& p_model_manager, double p_value);

  // The model got another constraint.
  void add_constraint(const Model_Manager& p_model_manager,
                      double p_activity);

  // Whether the scores are what the current state gives. For tests.
  bool verify() const;

  const Con& con(size_t p_con_idx) const
  {
    return m_cons[p_con_idx];
  }

  const Var& var(size_t p_var_idx) const
  {
    return m_vars[p_var_idx];
  }

  Var& var(size_t p_var_idx)
  {
    return m_vars[p_var_idx];
  }

  const Row& row(size_t p_con_idx) const
  {
    return m_rows[p_con_idx];
  }

  // The constraints of a variable except for the objective, in the order
  // of the model.
  Term_Span column(size_t p_var_idx) const
  {
    return span(m_terms, m_columns[p_var_idx]);
  }

  static bool is_equality(const Con& p_con)
  {
    return (p_con.gap_mask >> 63) == 0;
  }

  static double gap(const Con& p_con, double p_activity)
  {
    return std::bit_cast<double>(
        std::bit_cast<uint64_t>(p_activity - p_con.constant) &
        p_con.gap_mask);
  }

  bool is_satisfied(const Con& p_con, double p_activity) const
  {
    return gap(p_con, p_activity) <= m_tolerance;
  }

  // What a change of the activity by p_step gives, in units of the weight:
  // 2 or -2 when it makes the constraint satisfied or violated, 1 or -1
  // when it gets a violated constraint closer to its bound or not, and
  // twice as much for an equality.
  int64_t part(const Con& p_con, double p_activity, double p_step) const
  {
    const double old_gap = gap(p_con, p_activity);
    const double new_gap = gap(p_con, p_activity + p_step);
    const bool old_sat = old_gap <= m_tolerance;
    const bool new_sat = new_gap <= m_tolerance;
    const int64_t size = (old_sat ^ new_sat) * 2 + (!old_sat & !new_sat);
    const int64_t scaled = size << is_equality(p_con);
    return new_gap < old_gap ? scaled : -scaled;
  }

  // The score of changing a variable, without the objective.
  int64_t score(size_t p_var_idx, double p_delta) const
  {
    const Var& var = m_vars[p_var_idx];
    const bool is_flip = var.binary && p_delta == 1 - 2 * var.value;
    int64_t result = is_flip ? flip_score(p_var_idx) : 0;
    for (const Term& term :
         is_flip ? span(m_direct_terms, m_direct_columns[p_var_idx])
                 : column(p_var_idx))
    {
      const Con& con = m_cons[term.con_idx];
      result += part(con, con.activity, term.coeff * p_delta) * con.weight;
    }
    return result;
  }

  // The part of the score of flipping a binary variable that comes from
  // the constraints that are not direct.
  int64_t flip_score(size_t p_var_idx) const
  {
    const Var& var = m_vars[p_var_idx];
    return var.score + m_rise * var.violated_score;
  }

  void prefetch(size_t p_var_idx) const
  {
#if defined(__GNUC__)
    __builtin_prefetch(&m_vars[p_var_idx]);
#else
    (void)p_var_idx;
#endif
  }

  // Calls p_visit for the objective terms that can improve, in their
  // order: those of variables that are not at their cheapest value.
  template <typename Visit>
  void for_each_open_term(Visit p_visit) const
  {
    for (size_t word_idx = 0; word_idx < m_open_terms.size(); ++word_idx)
      for (uint64_t word = m_open_terms[word_idx]; word != 0;
           word &= word - 1)
        p_visit(64 * word_idx +
                static_cast<size_t>(std::countr_zero(word)));
  }

  void set_open(size_t p_obj_term_idx, bool p_open)
  {
    const uint64_t bit = uint64_t{1} << (p_obj_term_idx % 64);
    uint64_t& word = m_open_terms[p_obj_term_idx / 64];
    word = p_open ? word | bit : word & ~bit;
  }

  void set_objective_constant(double p_constant)
  {
    m_cons[0].constant = p_constant;
  }

  void set_objective_activity(double p_activity)
  {
    m_cons[0].activity = p_activity;
  }

  // Updates the scores of all variables of the constraint except for the
  // one that is being changed, which needs finish_move afterwards.
  void change_activity(size_t p_con_idx, double p_activity);

  // The variable has its new value, and its constraints have their new
  // activities.
  void finish_move(size_t p_var_idx, double p_value);

  // The weights of all violated constraints (p_con_idxs) increase by one.
  void raise_weights(const std::vector<size_t>& p_con_idxs)
  {
    for (const size_t con_idx : p_con_idxs)
      ++m_cons[con_idx].weight;
    ++m_rise;
  }

  void raise_objective_weight()
  {
    ++m_cons[0].weight;
  }

  void lower_objective_weight()
  {
    --m_cons[0].weight;
  }

  // The weight of a satisfied constraint decreases by one.
  void lower_weight(size_t p_con_idx);

private:
  // Where a variable's terms are. A column that outgrows its capacity
  // moves to the end.
  struct Column
  {
    size_t begin = 0;

    uint32_t size = 0;

    uint32_t capacity = 0;
  };

  bool m_active = false;

  double m_tolerance = 0;

  int64_t m_rise = 0;

  std::vector<Con> m_cons;

  std::vector<Row> m_rows;

  // Where the rows' pointers lead to, to notice that the model has moved
  // them.
  const Model_Con* m_model_cons = nullptr;

  std::vector<Var> m_vars;

  // One bit for each objective term.
  std::vector<uint64_t> m_open_terms;

  std::vector<Column> m_columns;

  std::vector<Term> m_terms;

  // The direct constraints of binary variables.
  std::vector<Column> m_direct_columns;

  std::vector<Term> m_direct_terms;

  static Term_Span span(const std::vector<Term>& p_terms,
                        const Column& p_column)
  {
    const Term* first = p_terms.data() + p_column.begin;
    return {first, first + p_column.size};
  }

  static void
  append(std::vector<Term>& p_terms, Column& p_column, const Term& p_term);

  Con make_con(const Model_Con& p_con) const;

  Row make_row(const Model_Con& p_con) const;

  Var make_var(const Model_Manager& p_model_manager,
               size_t p_var_idx) const;

  // Whether all parts are the same for both activities.
  bool is_unchanged(const Con& p_con,
                    const Row& p_row,
                    double p_old_activity,
                    double p_new_activity) const;

  // Adds what each variable's part is now, times p_factor.
  void add_parts(size_t p_con_idx, int64_t p_factor, int64_t p_violated);

  void compute_score(size_t p_var_idx);
};
