// [smoke] 冒煙測試：確認建置、連結與 doctest 都正常
#include "doctest/doctest.h"

#include "chassis/units.hpp"

TEST_CASE("wrap_angle keeps angles in (-pi, pi]") {
  CHECK(chassis::wrap_angle(0.0f) == doctest::Approx(0.0f));
  CHECK(chassis::wrap_angle(3.5f * 3.14159265f) == doctest::Approx(-0.5f * 3.14159265f).epsilon(1e-4));
  CHECK(chassis::wrap_angle(-3.14159265f) == doctest::Approx(3.14159265f).epsilon(1e-5));
  CHECK(chassis::wrap_angle(3.14159265f) == doctest::Approx(3.14159265f).epsilon(1e-5));
}
