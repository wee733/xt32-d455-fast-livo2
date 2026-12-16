#include <source_location>
#include <string>
#include "standstill.h"
#include <stdexcept>
#include <limits>

int main() {
  Standstill detector;
  auto frame = [&](int tick, double distance, double rate, double accel, int beams, double speed=0) {
    detector.begin(speed);
    for (int i=0; i<20; ++i) detector.imu(rate, {accel,0,9.81});
    for (int i=0; i<beams; ++i) {
      const double a = i*3.141592653589793/1000;
      // A circular wall viewed from a sensor translated along X.
      const double r = std::sqrt(4-std::pow(distance*std::sin(a),2)) - distance*std::cos(a);
      detector.ray(r*std::cos(a), r*std::sin(a), 0);
    }
    return detector.detected(tick*0.1);
  };
  auto require = [](bool ok, std::source_location where = std::source_location::current()) {
    if (!ok) throw std::runtime_error("Standstill classification failed at line " + std::to_string(where.line()));
  };
  for (int i=0; i<10; ++i) require(frame(i,0,.009,0,2000)==(i>=5));
  require(!frame(10,0,.04,0,2000));
  for (int i=11; i<18; ++i) require(frame(i,0,.009,0,2000)==(i>=16));
  require(!frame(18,0,.009,.2,2000));
  for (int i=19; i<40; ++i) require(!frame(i,.005*(i-19),.009,0,2000));
  // An intentionally unchanged scan with nonzero velocity models a parallel corridor.
  for (int i=0; i<15; ++i) require(!frame(40+i,0,.009,0,2000,.20));
  for (int i=0; i<21; ++i) require(!frame(55+i,.002*i,.009,0,2000));
  require(!frame(76,0,.04,0,2000));
  for (int i=77; i<87; ++i) require(frame(i,0,.009,0,2000)==(i>=82));
  require(!frame(87,0,.009,0,500));
  for (int i=88; i<97; ++i) require(!frame(i,0,std::numeric_limits<double>::quiet_NaN(),0,2000));
}
