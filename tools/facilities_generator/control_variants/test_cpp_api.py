"""Regression tests for lowering C bindings to C++ member methods."""

from types import SimpleNamespace
import unittest

from api_docs import Contracts, declarations
from cpp_api import avoid_shadowing, cpp_body, methods_for


def render(record, definition, documentation, path="example.h"):
    """Render a small unit using the production parser and Doxygen mapping."""
    unit = SimpleNamespace(name=path, blocks=[("type", record), ("function", definition)])
    docs = Contracts(())
    function = next(declarations(documentation + "\n" + definition))
    docs.docs[function.name] = function
    return cpp_body(unit, docs, methods_for({path: unit}))


class MemberNames(unittest.TestCase):
    def test_rename_only_conflicts_and_keep_documented_directions(self):
        output = render(
            "typedef struct { int raw; int base; } encoder_t;",
            """static inline void ctl_step_encoder(encoder_t* enc, int raw, int gain)
            {
                enc->raw = raw;
                int base = enc->base * gain;
                enc->base = base + raw;
            }""",
            """/**
             * @brief Update one position.
             * @param[in,out] enc State.
             * @param[in] raw New raw count.
             * @param[in] gain Unit conversion.
             */""",
        )
        self.assertIn("void step(int raw_arg, int gain)", output)
        self.assertIn("@param[in] raw_arg New raw count.", output)
        self.assertIn("@param[in] gain Unit conversion.", output)
        self.assertNotIn("@param[in,out] enc", output)
        self.assertIn("this->raw = raw_arg;", output)
        self.assertIn("int base_local = this->base * gain;", output)
        self.assertIn("this->base = base_local + raw_arg;", output)

    def test_scope_candidates_and_field_access(self):
        result = avoid_shadowing(
            """void sample(state_t* s, int raw, int raw_arg)
            {
                for (int axis = 0; axis < 2; ++axis)
                    s->axis[axis] = raw + raw_arg;
                record("raw", axis, s->raw, other.raw);
            }""",
            {"axis", "raw", "raw_arg2"},
        )
        self.assertIn("int raw_arg3, int raw_arg", result)
        self.assertIn("int axis_local = 0; axis_local < 2; ++axis_local", result)
        self.assertIn("s->axis[axis_local] = raw_arg3 + raw_arg;", result)
        self.assertIn('record("raw", axis, s->raw, other.raw);', result)

    def test_borrowed_axes_remain_nullable_after_renaming(self):
        output = render(
            "typedef struct { ctl_vector2_t* iab; ctl_vector2_t* vab; } inv_t;",
            """static inline void ctl_attach_inv(inv_t* inv, ctl_vector2_t* iab, ctl_vector2_t* vab)
            {
                inv->iab = iab;
                inv->vab = vab;
            }""",
            """/**
             * @brief Bind live channels.
             * @param[in,out] inv Inverter.
             * @param[in] iab Current.
             * @param[in] vab Optional voltage.
             */""",
            "digital_power/inv/inv_neg_ctrl.h",
        )
        for port in ("iab", "vab"):
            self.assertIn(f"const CtlScalar* {port};", output)
            self.assertIn(f"this->{port} = {port}_arg ? {port}_arg->dat : nullptr;", output)


if __name__ == "__main__":
    unittest.main()
