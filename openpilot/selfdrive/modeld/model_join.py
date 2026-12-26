"""Fresh vehicle-state gate shared by external inference backends."""


def fresh_vehicle(now, valid, received):
  required = ('carState', 'selfdriveState', 'carControl')
  return all(valid.get(k, False) and 0 <= now - received.get(k, -1e6) < .25 for k in required)


def disengaged(messages):
  """openpilot neither steers nor drives, so nothing follows a model that changes."""
  ss, cc = messages['selfdriveState'], messages['carControl']
  return not (ss.enabled or ss.active or cc.enabled or cc.latActive or cc.longActive)


def may_join(now, messages, valid, received):
  if not fresh_vehicle(now, valid, received):
    return False
  cs = messages['carState']
  return (cs.standstill and abs(cs.vEgo) < .01) or cs.steeringPressed
