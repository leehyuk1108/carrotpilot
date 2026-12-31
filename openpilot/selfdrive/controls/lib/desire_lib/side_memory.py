"""Cars close beside us that the radar no longer sees.

The front radar loses a car in the next lane about 4-8 m ahead, and the blind-spot monitor sees it only 4-10 s later (Traverse logs 2026-12-27..30;
the camera shows it beside the hood all that time). Until then each of them is taken to go on at the speed it had."""
from dataclasses import dataclass, field

from openpilot.common.realtime import DT_MDL

BEHIND = -8.0       # m: with its rear bumper so far behind our front one the blind-spot monitor sees it
MAX_SEC = 10.0      # and longer than this nobody knows where it is
MARGIN = 8.0        # m: beyond the distance that blocks, cars are followed so much farther
SAME = 5.0, 5.0     # m, m/s from what it should be: one that has kept its track id in the next lane is that car, two do not fit there so close together.
OTHERS = 2.0, 2.0   # In another lane they do, and the radar gives the id of a lost one to others, too
MOVING = 1.0        # m/s: what has never moved is a post or a parked car. Those are only heeded while they are seen
TRACK_SEC = 0.5     # what has its track id so long after it was lost is another car
AWAY_SEC = 0.25     # it has left the next lane when it is seen elsewhere for so long without a gap: a single look may be wrong


@dataclass
class Car:
  d_rel: float
  speed: float
  track_id: int
  lost_sec: float = 0.0       # since it was last seen in the next lane
  away_sec: float = 0.0
  seen_at: float = 0.0        # how far ahead it was when the radar saw it last


@dataclass
class SideMemory:
  cars: list[Car] = field(default_factory=list)

  @staticmethod
  def _seen(objects) -> dict:
    # the corner radar clips what is beside or behind us to 0 m: that does not tell where it is
    return {track_id: (d_rel, speed, beside) for d_rel, speed, track_id, beside in objects if 0.1 < d_rel < 160.0 and track_id >= 0}

  def update(self, v_ego: float, side, ahead, others, close: float) -> bool:
    """Whether a car that the radar has lost must still be within `close` m ahead of us in the next lane, or beside us.
    side, ahead: (d_rel, speed, track id, in the next lane) of what the radar sees on that side and in our own lane; others: the track ids on our
    other side. No car gets there without having been in our lane.
    A lost one that comes back under another track id is two cars from then on: to tell it from the others there is not possible for certain."""
    seen = self._seen(side) | {track_id: (d_rel, speed, False) for track_id, (d_rel, speed, _) in self._seen(ahead).items()}
    others = set(others) - seen.keys()
    for car in self.cars:
      car.d_rel += (car.speed - v_ego) * DT_MDL
      d_rel, speed, beside = seen.get(car.track_id, (float("inf"), 0.0, False))
      car.lost_sec += DT_MDL
      known = car.lost_sec < TRACK_SEC + DT_MDL / 2
      far, fast = SAME if beside and car.lost_sec < 1.5 * DT_MDL else OTHERS
      there = known and abs(d_rel - car.d_rel) < far and abs(speed - car.speed) < fast
      if there:
        del seen[car.track_id]
        car.d_rel = car.seen_at = d_rel
        car.speed = speed
      elif car.track_id in seen or car.track_id in others or not known:
        car.track_id = -1     # it is no longer that of this car, for good
      if there and beside:
        car.lost_sec = 0.0
      car.away_sec = car.away_sec + DT_MDL if there and not beside else 0.0
    self.cars = [car for car in self.cars if BEHIND < car.d_rel <= close + MARGIN and car.lost_sec <= MAX_SEC and car.away_sec < AWAY_SEC]
    self.cars += [Car(d_rel, speed, track_id, seen_at=d_rel) for track_id, (d_rel, speed, beside) in seen.items()
                  if beside and speed > MOVING and d_rel <= close + MARGIN]
    return any(car.lost_sec > 0 and car.seen_at <= close and car.d_rel <= close for car in self.cars)
