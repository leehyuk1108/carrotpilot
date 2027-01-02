"""TBT turn lifetime anchored to wheel-speed distance, with driver abort evidence."""
import math

TURN_EARLY_DISTANCE_M = 68.0  # 기존 43m 대비 +25m(약 20m 이상) 앞에서 좌·우회전 깜빡이 미리 점등
SAME_TURN_WINDOW_M = 35.0


class Travel:
  def __init__(self):
    self.previous = None
    self.distance = 0.
    self.epoch = 0

  def update(self, now, speed, valid, *, standstill=False, gear=None):
    # The filtered estimate can cross zero while the wheels confirm a D stop.
    # Preserve the distance anchor through that noise, including a long red light.
    if standstill and gear == 'drive' and -.1 < speed < 0:
      speed = 0.
    old, self.previous = self.previous, (now, speed) if valid and math.isfinite(speed) and speed >= 0 else None
    if self.previous is None or old is not None and not 0 < now-old[0] <= .35:
      self.epoch += 1
      return None
    if old is not None:
      self.distance += (speed+old[1])*.5*(now-old[0])
    return self.epoch, self.distance


class TurnJourney:
  def __init__(self):
    self.cue = None
    self.mode = None
    self.active = None
    self.pending = None
    self.reason = 'idle'
    self.cancelled_until = 0.
    self.consumed_turn = None  # (epoch, turn_travel_pos, direction)
    self.last_now = None

  def cancel(self, now):
    if self.active is not None:
      self.consumed_turn = (self.active['epoch'], self.active['turn'], self.active['direction'])
    self.active = None
    self.pending = None
    self.reason = 'driver_override'
    self.cancelled_until = max(self.cancelled_until, now + 3.)

  def _is_consumed(self, epoch, turn_pos, direction):
    if self.consumed_turn is None:
      return False
    c_epoch, c_pos, c_dir = self.consumed_turn
    return c_epoch == epoch and c_dir == direction and abs(turn_pos - c_pos) <= SAME_TURN_WINDOW_M

  def start(self, now, direction, distance, travel, heading, target):
    turn_pos = travel[1] + distance
    self.active = {'direction': direction, 'start': now, 'end': turn_pos + 35.,
                   'turn': turn_pos, 'epoch': travel[0], 'heading': heading,
                   'rotation': 0., 'entered': False,
                   'target': target, 'centred': None, 'peak_angle': 0.}
    self.consumed_turn = (travel[0], turn_pos, direction)
    self.reason = 'approach'

  def update(self, now, mode, valid, cue, direction, atc_type, *, travel, distance, speed, angle,
             heading, pressed, torque, target=None, cancelled=False, x_turn_info=0, yaw_rate=0.):
    previous, self.cue = self.cue, cue
    prev_now, self.last_now = self.last_now, now
    dt = now - prev_now if (prev_now is not None and 0. < now - prev_now <= .35) else 0.
    changed, self.mode = self.mode != mode, mode
    heading_ok = heading is not None and math.isfinite(heading)
    # 정차 대기 중 livePose(posenetOK) 일시 드롭으로 heading이 None이 되어도 이미 켜진 좌·우회전 깜빡이를 끄지 않는다.
    if (not valid or not mode or changed or travel is None or cancelled or
        not all(math.isfinite(v) for v in (now, cue, speed, angle, torque, travel[1]))):
      self.active, self.pending, self.reason = None, None, 'inputs'
      return None

    fresh = (previous is not None and cue != previous and 0 <= now-cue < .35 and
             direction in ('left', 'right') and atc_type == 'turn '+direction and
             distance is not None and math.isfinite(distance) and 0 <= distance <= 270 and
             now >= self.cancelled_until)

    early_dir = 'left' if x_turn_info == 1 else 'right' if x_turn_info == 2 else None
    early_limit = 80. if (early_dir and atc_type == 'turn ' + early_dir) else TURN_EARLY_DISTANCE_M
    early = (not fresh and early_dir is not None and atc_type in ('turn ' + early_dir, 'atc ' + early_dir) and
             distance is not None and math.isfinite(distance) and 0 < distance <= early_limit and
             now >= self.cancelled_until)

    if fresh or early:
      trig_dir = direction if fresh else early_dir
      turn_pos = travel[1] + distance
      if self.active is None:
        if not self._is_consumed(travel[0], turn_pos, trig_dir):
          self.start(now, trig_dir, distance, travel, heading if heading_ok else None, target)
      elif fresh:
        a = self.active
        same_target = (a['target'] is not None and target is not None and a['target'] == target)
        same_turn = same_target or (a['direction'] == trig_dir and abs(turn_pos - a['turn']) <= SAME_TURN_WINDOW_M)
        # 조기 점등으로 이미 시작된 동일 교차로 회전에서 43m audioTurn 큐가 뒤이어 들어올 때 중복 예약하지 않는다.
        if not same_turn and turn_pos > a['turn'] + 10:
          self.pending = (trig_dir, turn_pos, target)

    a = self.active
    if not a:
      return None
    if (a['epoch'] != travel[0] or now-a['start'] >= 300 or
        (a['target'] is not None and target is not None and a['target'][2] != target[2])):
      self.active, self.pending, self.reason = None, None, 'route_or_distance'
      return None
    sign = 1 if a['direction'] == 'left' else -1
    delta = 0.
    if heading_ok:
      if a['heading'] is not None:
        delta = math.atan2(math.sin(heading - a['heading']), math.cos(heading - a['heading'])) * -sign
      a['heading'] = heading
    elif dt > 0. and math.isfinite(yaw_rate):
      # livePose가 일시 비활성인 동안에는 차량 요레이트 센서로 회전 각도를 적분한다.
      delta = (-yaw_rate * sign) * dt
    if speed >= 1/3.6:
      a['rotation'] += delta
    a['peak_angle'] = max(a['peak_angle'], angle*sign)
    a['entered'] |= angle*sign >= 30 and a['rotation'] >= math.radians(20)
    # The driver can abandon a started turn by steering through centre into
    # the opposite direction. A receiver status alone is not steering intent.
    opposite = (a['peak_angle'] >= 30 and pressed and torque*sign < 0 and
                angle*sign < 0 and speed >= 1/3.6)
    if opposite:
      self.consumed_turn = (a['epoch'], a['turn'], a['direction'])
      self.active, self.pending, self.reason = None, None, 'driver_opposite'
      self.cancelled_until = now+3.
      return None
    centred = abs(angle) <= 10 and speed >= 1/3.6
    a['centred'] = (now if a['centred'] is None else a['centred']) if centred else None
    complete = a['centred'] is not None and now-a['centred'] >= .4
    # Only a turn with measured rotation and selected-side steering can finish
    # on wheel return. Approach/traffic-light waits must not end at a straight
    # wheel. No settling delay after return within 20 degrees while moving.
    returned = a['entered'] and a['peak_angle'] > 30 and abs(angle) <= 20 and speed >= 1/3.6
    expired = travel[1] >= a['end'] and (complete or travel[1] >= a['end']+30)
    if returned or expired:
      self.consumed_turn = (a['epoch'], a['turn'], a['direction'])
      self.active, self.reason = None, 'completed'
      if self.pending:
        next_direction, next_turn, next_target = self.pending
        self.pending = None
        if -30 < next_turn-travel[1] <= 270:
          self.start(now, next_direction, next_turn-travel[1], travel, heading if heading_ok else None, next_target)
    if self.active:
      self.reason = 'turning' if self.active['entered'] else 'approach'
      return ('turn', self.active['direction'])
    return None
