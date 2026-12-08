#include <QMap>
#include <QSoundEffect>
#include <QString>

#include "selfdrive/hardware/hw.h"
#include "selfdrive/ui/ui.h"

const std::tuple<AudibleAlert, QString, int> sound_list[] = {
  // AudibleAlert, file name, loop count
  {AudibleAlert::ENGAGE, "engage.wav", 0},
  {AudibleAlert::DISENGAGE, "disengage.wav", 0},
  {AudibleAlert::REFUSE, "refuse.wav", 0},

  {AudibleAlert::PROMPT, "prompt.wav", 0},
  {AudibleAlert::PROMPT_REPEAT, "prompt.wav", QSoundEffect::Infinite},
  {AudibleAlert::PROMPT_DISTRACTED, "prompt_distracted.wav", QSoundEffect::Infinite},

  {AudibleAlert::WARNING_SOFT, "warning_soft.wav", QSoundEffect::Infinite},
  {AudibleAlert::WARNING_IMMEDIATE, "warning_immediate.wav", QSoundEffect::Infinite},

  {AudibleAlert::SLOWING_DOWN_SPEED, "slowing_down_speed.wav", 0},
  {AudibleAlert::BRAKE_READY, "brake_ready_ko.wav", 0},
  {AudibleAlert::CORNER_ENTRY, "corner_entry_ko.wav", 0},
  // Spoken, so it plays once per event rather than looping the way the
  // prompt chimes do -- a 1.45 s voice line on repeat is unusable.
  {AudibleAlert::STEER_REQUIRED, "steer_required_ko.wav", 0},
  {AudibleAlert::LANE_LOST, "lane_lost_ko.wav", 0},
  // "좌회전 깜빡이 변경 / 우회전 깜빡이 변경": the ATC turn prompt (atc_desire.AtcLaneGuide).
  {AudibleAlert::ATC_TURN_LEFT, "atc_turn_left_ko.wav", 0},
  {AudibleAlert::ATC_TURN_RIGHT, "atc_turn_right_ko.wav", 0},
  // "... 감속": ATC starts slowing for that instruction (controlsd, once each).
  {AudibleAlert::ATC_SLOW_LEFT, "atc_slow_left_ko.wav", 0},
  {AudibleAlert::ATC_SLOW_RIGHT, "atc_slow_right_ko.wav", 0},
  {AudibleAlert::ATC_SLOW_ROTARY, "atc_slow_rotary_ko.wav", 0},
  {AudibleAlert::ATC_SLOW_FORK, "atc_slow_fork_ko.wav", 0},
  {AudibleAlert::ATC_SLOW_TOLL, "atc_slow_toll_ko.wav", 0},
  {AudibleAlert::ATC_SLOW_UTURN, "atc_slow_uturn_ko.wav", 0},
  {AudibleAlert::ATC_SLOW_ARRIVE, "atc_slow_arrive_ko.wav", 0},
};

class Sound : public QObject {
public:
  explicit Sound(QObject *parent = 0);

protected:
  void update();
  void setAlert(const Alert &alert);

  Alert current_alert = {};
  // What the effects were last set to, so the volume is only written when it
  // moves. Starts at the value the constructor gives them.
  float current_volume = Hardware::MIN_VOLUME;
  QMap<AudibleAlert, QPair<QSoundEffect *, int>> sounds;
  SubMaster sm;
  uint64_t started_frame;
};
