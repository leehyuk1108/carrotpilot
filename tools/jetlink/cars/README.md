# The cars around, found in the road camera's picture

`hud_cars.py` looks for cars, trucks, motorcycles, bicycles and people in every third picture of the road camera, and
`openpilot/selfdrive/carrot/road_marks/cars.py` says where on the road they are. The HLV and custom clusters (`ClusterHudDisplayMode` 5 and 3)
and the web page's HLV and pretty modes draw those that the car's own sensors do not tell of. It is for display only.

## The network

YOLOX-tiny of Megvii, https://github.com/Megvii-BaseDetection/YOLOX, release 0.1.1rc0, `yolox_tiny.onnx`
(sha256 `427cc366d34e27ff7a03e2899b5e3671425c262ea2291f88bb942bc1cc70b0f7`), trained on COCO, under the Apache License 2.0 (`LICENSE`).
`make_engine.py` is all that was changed: the picture's size and colours, the kinds it tells of, and weights in half precision.

`yolox_tiny.1.trt10.3.0.engine` and `yolox_tiny.2.trt10.3.0.engine`, its first and its second half, were built from it with TensorRT
10.3.0, the one of L4T 36.4, on an Orin NX 8 GB. In 400 pictures of a drive the halves found the 1023 of the whole one, 1022 of them within
3 pixels, 0.03 on average. With another TensorRT nothing is looked for, and the rest goes on. It has not been loaded on an Orin Nano yet,
which has the same chip (T234, 1024 cores).

A Jetson does not build it by itself: that took 90 s and 1.7 GB, and beside the driving model slowed it from 26.4 to 32.7 ms, 54 at worst.

## What it takes (2026-12-28)

Orin NX 8 GB in MAXN_SUPER; the driving model (Springbok NOO v8) asked 20 times a second by a parked comma four over the real USB link, the
HLV cluster at 30 pictures a second with its map, the finder of road marks, and a real drive's recording. "As a Nano" is the same Jetson at
the clocks of an Orin Nano Super (GPU 1020 MHz, CPU 1.728 GHz). 400 pictures each, in ms, once everything has started; p99 is what 1 in 100
exceeds:

| driving model | on the Jetson: mean | p99 | max | with the way there and back: mean | p99 | max |
|---|---|---|---|---|---|---|
| NX, with this (the worse of two runs) | 29.6 | 32.7 | 34.9 | 36.8 | 42.4 | 48.9 |
| as a Nano, without | 31.1 | 33.2 | 34.8 | 37.9 | 42.8 | 44.7 |
| as a Nano, with it | 31.5 | 33.3 | 35.0 | 38.6 | 42.6 | 49.0 |
| as a Nano, with it and all of its start, 2026-12-29 | 31.5 | 33.9 | 35.8 | 38.6 | 43.4 | 48.4 |

More than 50 ms there and back costs the driving model a picture. As it was first, the start of the programs cost it up to 49 ms on the Jetson.
Since 2026-12-29 a program beside ours has it load only while the driving model rests (`hold_back`), and the memory keeps its clock
(`jetlink-gpu.conf`). The last row is that: 460 pictures, none left out. With ours started anew six times in 780 pictures it was 35.3 at most.

A look takes 11 ms on the NX and 13 ms as a Nano, up to 17 while the cluster draws. The driving model must not find us at work: it had 45 ms at
worst then. So a look begins when it has just finished a picture (`Rest`), which shows in how long that thread of `jetlink-server` has
worked. As a Nano some 17 ms are left until the next picture, too little for a whole look, so the network is cut into two halves of 6 to 9 ms
that look after two pictures in a row. Of 324 halves none reached into the driving model's time. When it was done with a picture too late for
a half before the next one, the half waits for that one; if it always takes so long (from some 37 ms), there is no better time, and they
overlap. It needs 400 MB. Not tried: a real Orin Nano.

## How well it does

Three recorded minutes of a Traverse with a comma four against its front radar: distances come out up to 2 % too short, and scatter by 4 % at
10 to 20 m, 6 % at 20 to 55 m and 10 % at 55 to 90 m; sideways by 0.2 to 0.6 m; speeds by 1 to 3 m/s. Bollards and the ends of guard rails
look like people to it, and `cars.py` sorts most of them out by their size. It sees only what the road camera sees: on a comma 3X, whose
picture is narrower, a car in the next lane from about 8 m ahead. Not tried: a comma 3X's own pictures, a drive with it, heavy rain.
