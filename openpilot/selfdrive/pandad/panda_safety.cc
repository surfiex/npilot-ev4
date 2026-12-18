#include "selfdrive/pandad/pandad.h"
#include "openpilot/cereal/messaging/messaging.h"
#include "common/swaglog.h"

namespace {
constexpr uint16_t HYUNDAI_CANFD_CAMERA_SCC_LONG_MASK = 0x0CU;  // LONGITUDINAL (4) | CAMERA_SCC (8)
}

void PandaSafety::configureSafetyMode(bool is_onroad) {
  if (is_onroad && !safety_configured_) {
    updateMultiplexingMode();

    auto car_params = fetchCarParams();
    if (!car_params.empty()) {
      LOGW("got %lu bytes CarParams", car_params.size());
      setSafetyMode(car_params);
      safety_configured_ = true;
    }
  } else if (!is_onroad) {
    initialized_ = false;
    safety_configured_ = false;
    log_once_ = false;
    prearmed_camera_scc_ = false;
    prearmed_safety_model_ = cereal::CarParams::SafetyModel::NO_OUTPUT;
    prearmed_safety_param_ = 0U;
    prearmed_alternative_experience_ = 0U;
  }
}

bool PandaSafety::tryPrearmCameraSccSafety() {
  // Only pre-arm when openpilot is enabled, SelectedCar_v2 is set (so live UDS FW query is skipped),
  // OBD multiplexing is off, and cached CarParams matches a Hyundai CAN-FD Camera-SCC longitudinal car.
  if (!params_.getBool("OpenpilotEnabledToggle") ||
      params_.get("SelectedCar_v2").empty() ||
      params_.getBool("ObdMultiplexingEnabled")) {
    return false;
  }

  std::string cp_bytes = params_.get("CarParamsPersistent");
  if (cp_bytes.empty()) {
    cp_bytes = params_.get("CarParamsCache");
  }
  if (cp_bytes.empty()) {
    return false;
  }

  try {
    AlignedBuffer aligned_buf;
    capnp::FlatArrayMessageReader cmsg(aligned_buf.align(cp_bytes.data(), cp_bytes.size()));
    cereal::CarParams::Reader cp = cmsg.getRoot<cereal::CarParams>();

    if (cp.getPassive() || cp.getDashcamOnly()) {
      return false;
    }
    auto safety_configs = cp.getSafetyConfigs();
    if (safety_configs.size() == 0) {
      return false;
    }

    const auto safety_model = safety_configs[0].getSafetyModel();
    const uint16_t safety_param = safety_configs[0].getSafetyParam();
    const uint16_t alt_exp = cp.getAlternativeExperience();
    if (safety_model != cereal::CarParams::SafetyModel::HYUNDAI_CANFD ||
        (safety_param & HYUNDAI_CANFD_CAMERA_SCC_LONG_MASK) != HYUNDAI_CANFD_CAMERA_SCC_LONG_MASK) {
      return false;
    }

    LOGW("pre-arming Camera-SCC safety model: %d, param: %d, alternative experience: %d",
         (int)safety_model, safety_param, alt_exp);
    panda_->set_alternative_experience(alt_exp);
    panda_->set_safety_model(safety_model, safety_param);
    prearmed_camera_scc_ = true;
    prearmed_safety_model_ = safety_model;
    prearmed_safety_param_ = safety_param;
    prearmed_alternative_experience_ = alt_exp;
    return true;
  } catch (const std::exception &e) {
    LOGW("pre-arm Camera-SCC CarParams parse failed: %s", e.what());
    return false;
  }
}

void PandaSafety::updateMultiplexingMode() {
  // Initialize to pre-armed Camera-SCC (if eligible) or ELM327 without OBD multiplexing for fingerprinting
  if (!initialized_) {
    prev_obd_multiplexing_ = false;
    if (!tryPrearmCameraSccSafety()) {
      panda_->set_safety_model(cereal::CarParams::SafetyModel::ELM327, 1U);
    }
    initialized_ = true;
  }

  // Switch between multiplexing modes based on the OBD multiplexing request
  bool obd_multiplexing_requested = params_.getBool("ObdMultiplexingEnabled");
  if (obd_multiplexing_requested != prev_obd_multiplexing_) {
    prearmed_camera_scc_ = false;
    const uint16_t safety_param = obd_multiplexing_requested ? 0U : 1U;
    panda_->set_safety_model(cereal::CarParams::SafetyModel::ELM327, safety_param);
    prev_obd_multiplexing_ = obd_multiplexing_requested;
    params_.putBool("ObdMultiplexingChanged", true);
  }
}

std::string PandaSafety::fetchCarParams() {
  if (!params_.getBool("FirmwareQueryDone")) {
    return {};
  }

  if (!log_once_) {
    LOGW("Finished FW query, Waiting for params to set safety model");
    log_once_ = true;
  }

  if (!params_.getBool("ControlsReady")) {
    return {};
  }
  return params_.get("CarParams");
}

void PandaSafety::setSafetyMode(const std::string &params_string) {
  AlignedBuffer aligned_buf;
  capnp::FlatArrayMessageReader cmsg(aligned_buf.align(params_string.data(), params_string.size()));
  cereal::CarParams::Reader car_params = cmsg.getRoot<cereal::CarParams>();

  auto safety_configs = car_params.getSafetyConfigs();
  uint16_t alternative_experience = car_params.getAlternativeExperience();

  cereal::CarParams::SafetyModel safety_model = safety_configs[0].getSafetyModel();
  uint16_t safety_param = safety_configs[0].getSafetyParam();

  if (prearmed_camera_scc_ &&
      safety_model == prearmed_safety_model_ &&
      safety_param == prearmed_safety_param_ &&
      alternative_experience == prearmed_alternative_experience_) {
    auto health_opt = panda_->get_state();
    if (health_opt &&
        health_opt->safety_mode_pkt == (uint8_t)safety_model &&
        health_opt->safety_param_pkt == safety_param &&
        health_opt->alternative_experience_pkt == alternative_experience) {
      LOGW("Camera-SCC safety model already pre-armed (model: %d, param: %d), skipping redundant reset",
           (int)safety_model, safety_param);
      return;
    }
  }

  LOGW("setting safety model: %d, param: %d, alternative experience: %d", (int)safety_model, safety_param, alternative_experience);
  panda_->set_alternative_experience(alternative_experience);
  panda_->set_safety_model(safety_model, safety_param);
}
