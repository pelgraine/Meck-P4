# LoRaGotchi in Meck-P4: notices

Meck-P4 as a whole is licensed under the GNU General Public License v3.0 (see
the `LICENSE` file at the top of the repository). The files in this folder (the
LoRaGotchi build, `CONFIG_MECK_LORAFISH`) carry code and artwork from two
MIT-licensed projects, and those parts stay under the MIT License. Their notices
follow.

`LoRaFishP4.cpp` and `LoRaFishP4.h` (the tank page, the fish screen and the
drawing helpers) are Meck-P4's own.

## LoRagotchi-DX

The pet engine (`LoRaFish.cpp`), the DX visit code in `LoRaFishMeshState.cpp`
and `MeckMesh.h`, and the other `LoRaFish*` headers (apart from
`LoRaFishP4.h` and `LoRaFishAquariumArt.h`), the `LoRaGotchi*` and
`LoRagotchi*` headers, `AdvertMenu.h` and `PetResetConfirmation.h` are from
[LoRagotchi-DX](https://github.com/DarkButterfly85/LoRagotchi-DX), as carried by
Meck Watch's fish build, with marked Meck edits. MIT License, Copyright (c) 2026
Robert Rayner / M0YNW and the LoRagotchi-DX contributors (DrToxic, flackrat,
pelgraine and others).

The egg, hatching, memorial headstone and glint drawings in
`LoRaFishAquariumArt.cpp` are smooth redrawings for the P4 of LoRagotchi-DX's
life art and mesh sparkle.

LoRagotchi-DX's credits list bedtime quiet (`LoRaFishBedtime.h`), the
power-safe pet save (`LoRaFishSafeSave.h`, also used by `LoRaFishIdentity.h`)
Range Check (`LoRaFishRangeCheck.h`) and the RF monitor, whose statistics
(`LoRaFishRfStats.h`) feed mesh weather here, as taken from or inspired by **LODESTAR ORION**, by Aries
Thorne and Todd Steinhauer, with Wolf Reactive Systems / FEAR REACTIVE, used
with the authors' permission.

```
MIT License

Copyright (c) 2025 Scott Powell / rippleradios.com
Copyright (c) 2026 Robert Rayner / M0YNW (LoRaGotchi DX modifications)

Permission is hereby granted, free of charge, to any person obtaining a copy
of this software and associated documentation files (the "Software"), to deal
in the Software without restriction, including without limitation the rights
to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
copies of the Software, and to permit persons to whom the Software is
furnished to do so, subject to the following conditions:

The above copyright notice and this permission notice shall be included in all
copies or substantial portions of the Software.

THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE
SOFTWARE.
```

## LoRagotchi-Aquarium

The tank scenery and the animals' shapes, colours and movement in
`LoRaFishAquariumArt.cpp` are a 2D side view of the art in
[LoRagotchi-Aquarium](https://github.com/DrToxic/LoRagotchi-Aquarium)
(`tank/art.py`, `tank/water_art.py`, `tank/anglerfish.py`, `tank/reef_art.py`,
`tank/water_motion.py`), redrawn for the P4. MIT License.

```
MIT License

Copyright (c) 2026 Ashley 'DrToxic' Devine
Copyright (c) 2026 LoRagotchi Community Tank contributors

Permission is hereby granted, free of charge, to any person obtaining a copy
of this software and associated documentation files (the "Software"), to deal
in the Software without restriction, including without limitation the rights
to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
copies of the Software, and to permit persons to whom the Software is
furnished to do so, subject to the following conditions:

The above copyright notice and this permission notice shall be included in all
copies or substantial portions of the Software.

THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE
SOFTWARE.
```
