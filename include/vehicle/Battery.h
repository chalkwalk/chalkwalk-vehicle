#pragma once
// An electric car's traction battery: charge, internal resistance, temperature, and the power it
// can give and take. Values: a ~84 kWh, 800 V-class pack (published for current performance
// EVs); resistance, thermal mass, cooling and the derating curves are priors (DESIGN §10).
#include <algorithm>
#include <cmath>

namespace race {

struct BatterySpec {
  float usableKWh = 80.f, volts = 697.f, ohms = 0.06f;
  float heatCapacity = 5.2e5f;   // J/K: ~520 kg of cells and frame at ~1000 J/(kg K)
  float coolWPerK = 450.f, coolantC = 22.f;
  float regenW = 270e3f;         // what it accepts, warm and part charged
  float driveEff = 0.93f;        // motors and inverters, each way
};

class Battery {
 public:
  explicit Battery(const BatterySpec& s = {}) : s_(s) {}
  static constexpr float kStartSoc = 0.8f;  // (as makers advise for every day: at 0.9 it takes back only two thirds of its power. A prior)
  void charge(float soc = kStartSoc, float tempC = 25.f) { soc_ = soc; tempC_ = tempC; }
  float soc() const { return soc_; }
  float tempC() const { return tempC_; }
  float powerW() const { return powerW_; }  // at the terminals, + out
  const BatterySpec& spec() const { return s_; }
  // the share of full power it can give: falls below 20% charge and above 52 C
  float driveLimit() const {
    if (soc_ <= 0.f) return 0.f;
    const float c = soc_ > 0.2f ? 1.f : 0.45f + 0.55f * soc_ / 0.2f;
    return c * std::clamp(1.f - 0.6f * (tempC_ - 52.f) / 13.f, 0.4f, 1.f);
  }
  // the share of regenW it can take: falls above 85% charge (to none when full) and when hot
  float regenLimit() const {
    return std::clamp((1.f - soc_) / 0.15f, 0.f, 1.f) * std::clamp(1.f - 0.6f * (tempC_ - 52.f) / 13.f, 0.4f, 1.f);
  }
  // mechanical power at the motors' shafts, W: + driving, - regenerating. cooled: its coolant loop is whole
  void step(float mechW, float dt, bool cooled = true) {
    powerW_ = mechW >= 0.f ? mechW / s_.driveEff : mechW * s_.driveEff;
    const float amps = powerW_ / s_.volts, lossW = amps * amps * s_.ohms;
    soc_ = std::clamp(soc_ - (powerW_ + lossW) * dt / (s_.usableKWh * 3.6e6f), 0.f, 1.f);
    tempC_ += (lossW - (cooled ? s_.coolWPerK : 30.f) * (tempC_ - s_.coolantC)) / s_.heatCapacity * dt;
  }

 private:
  BatterySpec s_;
  float soc_ = kStartSoc, tempC_ = 25.f, powerW_ = 0.f;
};

// The motors and inverters together: what they lose heats them, their coolant takes it away. Whole, the
// loop holds full power for ever; without coolant they heat within minutes and the inverters cut
// the current back. All priors: windings, cores and inverters of ~40 kJ/K, 500 W/K with coolant (at 40 C) and
// 25 W/K to the air without, full power to 120 C and a quarter of it from 150.
class DriveUnits {
 public:
  void step(float lossW, float dt, bool cooled) {
    tempC_ += (lossW - (cooled ? 500.f * (tempC_ - 40.f) : 25.f * (tempC_ - 25.f))) / 4.0e4f * dt;
  }
  float limit() const { return std::clamp(1.f - 0.75f * (tempC_ - 120.f) / 30.f, 0.25f, 1.f); }
  float tempC() const { return tempC_; }

 private:
  float tempC_ = 40.f;
};

}  // namespace race
