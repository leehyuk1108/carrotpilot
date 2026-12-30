// How FFSD mode paints the road. Everything here was measured on photographs of a real FSD screen, with the cars at the same size; the
// external HUD's FFSD cluster has the same numbers. Pretty mode keeps its own (pretty_model.js SHAPE).
import { REAR_M, SCENE_FAR_M, smooth } from './pretty_model.js';

/** Every car is drawn at this share of its size, ours too: it fills a little more than half of its lane, as on that screen. The road stays
 * as it is. A person and a motorcycle would be too small to be seen. NOSE_M: our front bumper then. */
export const CAR_SCALE = 0.9, KIND_SCALE = Object.freeze({ car: CAR_SCALE, truck: CAR_SCALE, moto: 1.15, ped: 1.25 });
export const EGO_LENGTH_M = 5.23 * CAR_SCALE, NOSE_M = REAR_M + EGO_LENGTH_M;

/** Bright up to here, then softly gone on the way to the horizon. */
export const CLEAR_M = 40;
export const roadFade = (forward) => 1 - smooth(forward, CLEAR_M, SCENE_FAR_M);
/** Lines far to our side are fainter: whole up to 9 m from the middle of our lane, half from 18 m on. */
export const ASIDE = Object.freeze([9, 18, 0.5]);
export const aside = (off) => 1 - (1 - ASIDE[2]) * smooth(Math.abs(off), ASIDE[0], ASIDE[1]);

/** Our path is brightest at our bumper and has its far colour from so many metres ahead of it (from, to). */
export const TURN_M = Object.freeze([1, 10]);
/** Where the road ends there is one thin line and a band outside of it: at night a faint one that begins at the line and is gone at its
 * end, by day an even one, darker than what is outside. EDGE_RISE: metres outside where it begins, is whole, begins to go and is gone. */
export const EDGE_WIDE_M = 0.9, EDGE_LINE_M = 0.1;
export const EDGE_RISE = Object.freeze({ dark: Object.freeze([0, 0.12, 0.12, EDGE_WIDE_M]), light: Object.freeze([-1, -0.5, 0.6, 0.76]) });
const STRIPS = 9;
/** The band as strips for the flat drawing: { from, to, light }. */
const bands = (light) => Object.freeze(Array.from({ length: STRIPS }, (_, i) => ({ from: EDGE_WIDE_M * i / STRIPS, to: EDGE_WIDE_M * (i + 1) / STRIPS, light: light(EDGE_WIDE_M * (i + 0.5) / STRIPS) })));
export const edgeLight = (dark) => { const [a, b, c, d] = EDGE_RISE[dark ? 'dark' : 'light']; return (out) => smooth(out, a, b) * (1 - smooth(out, c, d)); };

/** dash: metres of paint, how often (how soft its ends are: ffsd_blur.js); width: of a solid and a dashed line; least: how thick a far
 * line stays, as a share of pretty mode's; path: half the width of our way. */
const shape = (dark) => Object.freeze({
  dash: Object.freeze({ length: 4, period: 6.4 }), width: Object.freeze({ solid: 0.12, dashed: 0.19 }), least: 0.8,
  bands: bands(edgeLight(dark)), kerb: Object.freeze([[EDGE_LINE_M / 2, 1]]), path: 0.85, turn: TURN_M, fade: roadFade, aside,
});
export const FFSD_SHAPE = Object.freeze({ dark: shape(true), light: shape(false) });

/** Our tail lamps, of the light they brake with (a Bolt and an Elantra have them apart), and the lamps in front, for what the car reports (egoState): the
 * running lights, the low beam and the high beam. As on the external HUD, cluster_ffsd_draw.py. */
export const TAIL_LEVEL = Object.freeze({ traverse: 0.55, bolt: 0.9, elantra: 0.5 });
export const FRONT_LIGHT = Object.freeze([[0, 0, 0], [0.9, 0, 0], [1, 1, 0], [1, 1, 1]].map(Object.freeze));
