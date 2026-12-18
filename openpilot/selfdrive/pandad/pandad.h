#pragma once

#include <string>

#include "common/params.h"
#include "selfdrive/pandad/panda.h"

void pandad_main_thread(std::string serial);

class PandaSafety {
public:
  PandaSafety(Panda *panda) : panda_(panda) {}
  void configureSafetyMode(bool is_onroad);

private:
  bool tryPrearmCameraSccSafety();
  void updateMultiplexingMode();
  std::string fetchCarParams();
  void setSafetyMode(const std::string &params_string);

  bool initialized_ = false;
  bool log_once_ = false;
  bool safety_configured_ = false;
  bool prev_obd_multiplexing_ = false;
  bool prearmed_camera_scc_ = false;
  cereal::CarParams::SafetyModel prearmed_safety_model_ = cereal::CarParams::SafetyModel::NO_OUTPUT;
  uint16_t prearmed_safety_param_ = 0U;
  uint16_t prearmed_alternative_experience_ = 0U;
  Panda *panda_;
  Params params_;
};
