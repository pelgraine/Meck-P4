# LoRaGotchi on Meck-P4: guide

LoRaGotchi is a virtual pet that lives on your MeshCore node. It hatches from an
egg, grows up over a week, and is fed by the mesh: the messages, acknowledgements
and adverts your node handles. You can send it to visit other people's tanks over
LoRa, host their pets in yours, and breed a new generation with a visitor.

The Meck-P4 LoRaGotchi build puts the Water edition of
[LoRagotchi-DX](https://github.com/DarkButterfly85/LoRagotchi-DX) inside Meck-P4,
with the tank drawn in the style of DrToxic's
[LoRagotchi-Aquarium](https://github.com/DrToxic/LoRagotchi-Aquarium). Everything
else in Meck-P4 works as usual: messages, contacts, maps, the Bluetooth app and
so on. The pet sits alongside them.

The pictures in this guide are mockups drawn on a PC by the firmware's own
drawing code with the same font, not photographs of the screen. Values such as
the clock, battery and packet counts are examples.

### Contents

- [Getting the build](#getting-the-build)
- [Where to find it](#where-to-find-it)
- [Your first pet](#your-first-pet)
- [The tank](#the-tank)
- [Life cycle](#life-cycle)
- [Feeding, happiness and cleaning](#feeding-happiness-and-cleaning)
- [Sleep](#sleep)
- [The fish screen and its keys](#the-fish-screen-and-its-keys)
- [Stats](#stats)
- [DX visits](#dx-visits)
- [Breeding and generations](#breeding-and-generations)
- [Options](#options)
- [Range Check](#range-check)
- [Mesh weather](#mesh-weather)
- [Bedtime quiet](#bedtime-quiet)
- [Files and saving](#files-and-saving)
- [What is different from LoRagotchi-DX](#what-is-different-from-loragotchi-dx)
- [Credits](#credits)

-----

## Getting the build

The LoRaGotchi build is for the **T-Display P4 with the AMOLED screen, the LR2021
radio and the K270 keyboard**, as a Bluetooth companion. It is not part of the
published release builds yet, so build it yourself from the Meck-P4 source:

1. Set up ESP-IDF as in the main README's
   [Building from Source](../../README.md#building-from-source), and in the
   Terminal on your Mac run `. $IDF_PATH/export.sh` from the Meck-P4 folder.
2. Build it:

   ```
   tools/ci/build-variant.sh amoled-LR2021-ble-fish
   ```

   This replaces the `sdkconfig` in your Meck-P4 folder with the LoRaGotchi
   build's settings. The firmware comes out as
   `release/meck-p4-<version>-amoled-LR2021-ble-fish-merged.bin`.
3. Flash it like any merged Meck-P4 image (replace the port and file name with
   yours):

   ```
   esptool --chip esp32p4 -p /dev/cu.usbmodemXXXX write-flash 0x0 release/meck-p4-<version>-amoled-LR2021-ble-fish-merged.bin
   ```

The build switch is `CONFIG_MECK_LORAFISH` (in menuconfig: Example Configuration >
**Meck: LoRaGotchi**). The C6 needs the ESP-Hosted firmware, as for every
Bluetooth build; see the [C6 flashing guide](c6flashingguide.md).

The pet's save files go on the SD card, so keep a card in.

-----

## Where to find it

There are two places:

- **The tank**: a home page of its own, between Timezones and Hibernate. From the
  home tiles, go Left and the tank page is the one you land on. It shows the
  aquarium with your pet in it, the usual clock and battery at the top, and the
  word LoRaGotchi in green where the page title goes.
- **The fish screen**: **Games > LoRaGotchi**. This is where the pet's menus are:
  Stats, DX Visit and Options.

<img src="images/loragotchi/01-tank-portrait.png" width="260" alt="Mockup: the tank page in portrait with an adult tropical fish">

The tank also works in landscape:

<img src="images/loragotchi/02-tank-landscape.png" width="560" alt="Mockup: the tank page in landscape">

-----

## Your first pet

The first time the build starts (and after a pet reset), the tank shows a
**CHOOSE WATER PET** prompt with an egg. Long-press the tank, or press **Enter**
on the keyboard while the tank page is showing, and the fish screen opens on the
chooser.

<img src="images/loragotchi/04-prompt.png" width="260" alt="Mockup: the Choose Water Pet prompt over the tank">

The chooser has four rows:

- **The animal.** Press Enter on this row to open the list and pick one of the
  15 water animals (Tropical fish, Blowfish, Shark, Dolphin, Whale, Seal, Shrimp,
  Squid, Lobster, Crab, Octopus, Jellyfish, Shell-dweller, Sea star, Anglerfish)
  or **Mystery egg**, which picks one for you when you select it.
- **Mystery colours** picks the pet's three colours for you.
- **Choose colours** lets you pick them yourself: Accent, Body and Eyes, each one
  of Coral, Tangerine, Gold, Mint, Lagoon, Orchid or Mono.
- **Start pet** finishes the setup. The pet's clock does not start until you
  choose this.

<img src="images/loragotchi/05-choose-water-pet.png" width="300" alt="Mockup: the Choose Water Pet screen">

If one of your saved contacts is a LoRaGotchi community aquarium marked with 🥚,
the fish screen may first offer **AQUARIUM EGGS**: an egg from that aquarium
instead of a new one. You can skip it.

You can change the animal later under **Options > Display > Pet species** without
resetting the pet.

-----

## The tank

The tank shows your pet swimming among the rocks, plants and sand, with bubbles
rising. Visitors swim in it too.

Along the bottom is a status line, for example `ADULT PKT:1284 UNR:2`:

- the pet's life stage (or `0` while it is an egg);
- **PKT**, how many radio packets your node has heard since it started;
- **UNR**, your unread messages.

A **long press on the tank** cleans it when there is mess to clean (see below).
The keyboard's Enter key on the tank page only opens the setup prompt; at other
times Enter is left to Meck's home navigation.

The tank is only drawn while its page is on screen with the screen on. The pet
keeps living when you are on another page or the screen is off.

-----

## Life cycle

| Age | Stage |
|---|---|
| First 5 minutes | Egg, with a countdown |
| Up to 1 hour | FRY |
| 1 to 6 hours | JUVENILE |
| 6 hours to 3 days | ADULT |
| 3 to 7 days | ELDER |
| 7 days | Memorial, then the next generation |

The egg sits on the sand and you can see the little one inside take shape as the
countdown runs. When it hatches, the halves fall away.

<img src="images/loragotchi/03-egg.png" width="260" alt="Mockup: the egg with its hatching countdown">

At seven days the pet's life ends. A headstone takes its place, with an egg for
the next generation beside it. Five minutes later that egg becomes the new pet's
egg, which hatches five minutes after that. The generation number goes up by one
each time and is shown on the Stats page.

<img src="images/loragotchi/08-memorial.png" width="260" alt="Mockup: the memorial headstone with the next generation's egg">

The pet's age keeps counting while the screen is off and while it sleeps.

-----

## Feeding, happiness and cleaning

The pet is fed by the mesh. Every received message, every acknowledgement of a
message you sent, every advert you send from the fish screen, and every contact
advert heard while no app is connected counts as an event. Every 10 events offer
a meal, at most one meal an hour. A meal adds 3 to happiness. If the tank page is
showing with the screen on, you see the pet eat.

No meals while the pet is an egg, at the memorial or asleep. Events during those
times, or during the hour after a meal, are not saved up for later.

Happiness runs from 0 to 100. It drops by 1 every 30 minutes the pet is awake,
plus 1 more for each piece of mess in the tank (up to 3). A meal leaves some mess
30 to 90 seconds later. **Long-press the tank** to clean it, which adds 3.

-----

## Sleep

The pet sleeps from 21:00 to 07:00 by default. Change the hours under
**Options > Schedule and Time**. Setting them to the same hour keeps the pet
awake all day. While asleep, happiness does not drop and the pet cannot start a
visit.

The time comes from Meck: the pet uses the clock and your Home timezone offset
(see [Timezones](../../README.md#timezones) in the main README), so there is no
separate UTC offset to set.

-----

## The fish screen and its keys

Open it with **Games > LoRaGotchi**. The back chevron at the top left returns to
the Games menu.

| K270 key | Touch | What it does |
|---|---|---|
| Right | Tap the right half | Next item or page |
| Left | Tap the left half | Previous item or page |
| Up / Down | Swipe up / down | Move up or down a list or field |
| | Swipe left / right | Next or previous page |
| Enter | Long press | Select, save, or do the page's action |
| Esc | Tap the header | Back one level |

The main pages are **Stats**, **DX Visit** and **Options**. Hints under the page
remind you of the main keys.

-----

## Stats

<img src="images/loragotchi/09-stats.png" width="300" alt="Mockup: the Stats page">

- **Age** in hours and minutes, and the generation (G1, G2 and so on).
- **Happy**, from 0 to 100.
- **RF** counts the mesh events that feed the pet, and **Msg** the messages it
  has seen.
- **ACK** counts acknowledged sends, and **BLE** shows whether the app is
  connected.

-----

## DX visits

Your pet can visit other people's tanks over LoRa, and theirs can visit yours.

**Opting in.** Put one of these in your node name (in the MeshCore app, or in
Meck's settings): 🐟 🐠 🐡 🦈 🐬 🐳 🐋 🦭 🦐 🦑 🦞 🦀 🐙 🪼 🐚 💦. Only contacts
with one of them in their name show up as places to visit. If your own name has
none, the fish screen reminds you once per start.

**Who you can visit.** Chat (companion) contacts with a marker in their name,
and LoRaGotchi tank repeaters, whose names start with `LRX1 ` and also carry a
marker. Other repeaters and room servers are left out.

**Sending a visit.** On the **DX Visit** page, press Enter to open the list of
tanks, choose one, and press Enter again to send your pet. Opening the list sends
nothing. When your pet is away, the same list brings it home.

**Hosting.** A visitor swims in your tank. To send it back, use
**Options > Send visitor home**.

Visits do not survive a restart: if your node restarts, your pet is back home and
any visitor is gone.

The build joins the **#loragotchi-dx** channel at start-up if a channel slot is
free. It is an ordinary MeshCore channel; pets travel by direct messages, not
through it.

-----

## Breeding and generations

When your pet is an adult or elder and is hosting an adult or elder visitor,
**Breed with visitor** appears in Options. Choose it to lay one egg, with colours
from both parents.

If your pet reaches the end of its life without an egg from a visitor, it lays
one on its own, with its own colours. Either way, the egg waits beside the
headstone and becomes the next generation.

-----

## Options

<img src="images/loragotchi/06-options.png" width="300" alt="Mockup: the Options page">

- **Send Advert**: Local (zero-hop), Flood (multi-hop), or Back without sending.
- **Breed with visitor**: only shown when breeding is possible.
- **Reset Pet**: asks first, with Cancel selected. Confirming starts a new egg at
  generation 1 and loses the current pet and any waiting egg. Your Meck settings,
  contacts and channels are kept.
- **Display**: Firmware theme, Fish color, Game rendering and Pet species.
- **Schedule and Time**: the Sleep and Wake hours.
- **Range Check**: see below.
- **Send visitor home**: only shown while you are hosting a visitor.

-----

## Range Check

"Can my pet reach anyone from here?" Range Check sends MeshCore's own zero-hop
node discover packet and listens for 10 seconds for nearby repeaters to
answer.

<img src="images/loragotchi/07-range-check.png" width="300" alt="Mockup: the Range Check page, ready">

Press Enter to check. The answer is graded from the best reply heard:

| Verdict | Meaning |
|---|---|
| GOOD | RSSI -100 dBm or better and SNR 4 dB or better |
| OK | RSSI -112 dBm or better and SNR -3 dB or better |
| WEAK | Heard, but worse than that |
| NONE | No repeater answered |

It also shows how many repeaters answered, and the best RSSI and SNR. You can
check again after 20 seconds. These grades are a guide, not a link budget.

-----

## Mesh weather

When the mesh suddenly gets much busier than it has been lately, the pet notices
and three glints twinkle around it for five seconds. "Much busier" means
the last minute had at least 2.5 times the average of the 30 minutes before it,
and at least 8 packets. It needs 10 minutes of history first, and twinkles at
most once every 3 minutes. This is only for show: it does not change anything
about the pet or the radio.

-----

## Bedtime quiet

While the pet is asleep, Meck's message tones stay silent, for channels and
direct messages alike. A direct message from a contact you have marked as a
favourite still plays its tone. The messages still arrive as usual.

-----

## Files and saving

The pet's files are on the SD card in `/sdcard/meshcore/`:

| File | What it holds |
|---|---|
| `lorafish.dat` | The pet (with `lorafish.tmp` while saving and `lorafish.bak`, the previous good copy) |
| `lorafish.cfg` | Display and schedule settings, the animal and the setup choices |
| `lfegg0.dat`, `lfegg1.dat` | Aquarium egg adoption records |
| `lorafish.id` | The pet's animal and colours (with `.idt` and `.idb` copies) |

The pet save is power-cut safe: each save is written to a new file, read back and
checked before it replaces the old one, and the previous good copy is kept as a
backup. If one copy is damaged, the pet loads from another.

DX visit state is kept in the P4's own flash (NVS, under `lfgdx`), not on the
card. As above, every start brings your pet home.

-----

## What is different from LoRagotchi-DX

The pet, its rules and its radio messages are LoRagotchi-DX's. The differences
are in how it fits into Meck-P4:

- The tank is a Meck home page and the menus are under Games, instead of one
  screen that cycles through pages.
- The fish screen has three main pages: Stats, DX Visit and Options. The Clock,
  Phone pairing, RF Monitor and GNSS pages are left out, because Meck has its
  own.
- The Guess game and the Sound menu are left out.
- Screen timeout and brightness are Meck's own settings, so those Display rows
  are left out. The schedule has Sleep and Wake only; the time offset comes from
  Meck's Home timezone.
- The RF Monitor row in Options opens Range Check.
- There is no command for giving the pet a name of its own; the header uses your
  node name.
- In this build, Maps gives back its picture memory when you leave it, so the
  tank's scenery has room.
- The egg, the hatching, the memorial headstone and the glints in the tank are
  drawn for the P4 screen.

-----

## Credits

- **LoRaGotchi**, created by **Robert Rayner (M0YNW)**.
- **[LoRagotchi-DX](https://github.com/DarkButterfly85/LoRagotchi-DX)**, the pet
  engine, Water edition and DX visits, by Robert Rayner (M0YNW) and the
  LoRagotchi-DX contributors, including DrToxic, flackrat and pelgraine. MIT
  License.
- **[LoRagotchi-Aquarium](https://github.com/DrToxic/LoRagotchi-Aquarium)** by
  **Ashley 'DrToxic' Devine** and the LoRagotchi Community Tank contributors: the
  tank scenery and the animals' shapes, colours and movement, redrawn here as a
  side view. MIT License.
- **LODESTAR ORION**, by **Aries Thorne** and **Todd Steinhauer**, with
  **Wolf Reactive Systems / FEAR REACTIVE**. LoRagotchi-DX credits ORION for the
  ideas behind bedtime quiet, the power-safe save and Range Check, used with the
  authors' permission.
- **MeshCore**, by Scott Powell / rippleradios.com. MIT License.

The full licence notices for the LoRaGotchi code and art are in
[`components/meshcore/lorafish/NOTICE.md`](../../components/meshcore/lorafish/NOTICE.md).
