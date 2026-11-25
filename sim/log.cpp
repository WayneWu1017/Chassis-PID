#include "sim/log.hpp"

#include <fstream>
#include <ios>

namespace sim {

const char* csv_header() {
  return "t,left_target,left_meas,left_true,left_duty,right_target,right_meas,right_true,"
         "right_duty,x,y,theta,odom_x,odom_y,odom_theta,left_count,right_count";
}

bool write_csv(const std::string& path, const std::vector<LogRow>& rows) {
  std::ofstream out(path, std::ios::out | std::ios::trunc);
  if (!out) {
    return false;
  }
  // 10 位有效數字：足以分辨 1 count 的角度差，又不會讓檔案太大
  out.precision(10);
  out << csv_header() << '\n';
  for (const LogRow& r : rows) {
    out << r.t << ',' << r.left_target << ',' << r.left_meas << ',' << r.left_true << ','
        << r.left_duty << ',' << r.right_target << ',' << r.right_meas << ',' << r.right_true
        << ',' << r.right_duty << ',' << r.x << ',' << r.y << ',' << r.theta << ',' << r.odom_x
        << ',' << r.odom_y << ',' << r.odom_theta << ',' << r.left_count << ','
        << r.right_count << '\n';
  }
  out.flush();
  return static_cast<bool>(out);
}

}  // namespace sim
