# TetherWorks

<p align="center"><img src="docs/images/cover.jpg" width="100%" alt="TetherWorks, a Space Engineers 2 prototype: a winch holds a cargo container on a steel cable in space, two smaller winches beside it"></p>

**[▶ Watch the cinematic preview on YouTube](https://youtu.be/ZSc7lTGvRS4)**

Steel cables with real physics for Space Engineers 2. Three winches, three magnetic anchors, and a cable that sags, swings, wraps around edges, and breaks when you ask too much of it.

## What it does

- **A physically simulated steel cable.** It has weight, stiffness and tension. It sags, swings and pulls tight, and it lies on, slides over and wraps around grids and terrain.
- **Engineers feel it too.** They push cables aside, and a tight cable holds them back.
- **Real forces on both ends.** The lighter grid moves more, and an off-centre pull turns it. The grids stay separate.
- **A magnetic head.** It locks straight on to other grids and to the ground. Anchors are optional and made only for precise locking: the head centres itself in the socket. Only force passes through: no electricity, no items, no access.
- **Storm wind.** The game's storms push hanging cables and free heads. Walls give shelter.
- **Honest limits.** The motor stalls, the brake slips, the magnet lets go, the cable snaps. Each has its own limit.
- **Repair by welding.** A broken cable damages its winch. Weld the winch up and it has a new cable.
- **Part of the game's own controls.** Control panel, toolbar, block groups, timers and event controllers all work.

| Catch | Lift |
|:---:|:---:|
| <img src="docs/images/catch.webp" width="430" alt="A winch on a crane lowers its magnetic head, the head locks into an anchor and turns green, and the slack cable bends"> | <img src="docs/images/lift.webp" width="430" alt="The slack cable tightens and lifts a cargo container of 40.9 t off the ground"> |
| The head finds the anchor and locks. | The winch takes up the slack and lifts. |

## Winches and anchors

<p align="center"><img src="docs/images/turntable.webp" width="100%" alt="Winches 1 m, 1.5 m and 3 m turn slowly while their heads go down, lock into the anchors 0.5 m, 1 m and 1.5 m, let go and come back"></p>

You find them in the build menu under **Mechanical → Winches**. They come with build stages, damage models and their own icons, and take your block colours. (The animation shows them at different scales.)

Each winch has an anchor that fits its head. Anchors are optional and made only for precise locking: the head centres itself in the socket, so you decide exactly where it sits. Without one, the head locks straight on to blocks and rock. Anchors need no electricity.

| | Winch 1 m | Winch 1.5 m | Winch 3 m |
|---|:---:|:---:|:---:|
| | <img src="docs/images/winch-1m.jpg" width="250" alt="Winch 1 m"> | <img src="docs/images/winch-1.5m.jpg" width="250" alt="Winch 1.5 m"> | <img src="docs/images/winch-3m.jpg" width="250" alt="Winch 3 m"> |
| **Good for** | small ships, light loads | cranes, towing | heavy lifting, large ships |
| **Cable** | 25 m, 18 mm thick | 100 m, 28 mm | 250 m, 88 mm |
| **Cable breaks at** | 200 kN | 500 kN | 5,000 kN |
| **Motor pulls** | 80 kN | 200 kN | 2,000 kN |
| **Brake holds** | 120 kN | 300 kN | 3,000 kN |
| **Magnet holds** | 240 kN | 600 kN | 6,000 kN |
| **Top speed** | 3 m/s | 2 m/s | 1 m/s |
| **Motor power, at most** | 180 kW | 300 kW | 1.5 MW |
| **To build** | 10 Steel Plate<br>12 Permanent Magnet<br>2 Construction Component<br>2 Motor | 16 Steel Plate<br>14 Permanent Magnet<br>4 Construction Component<br>2 Motor | 8 Steel Plate<br>20 Heavy-duty Plate<br>22 Permanent Magnet<br>20 Construction Component<br>2 Motor |
| | **Anchor 0.5 m** | **Anchor 1 m** | **Anchor 1.5 m** |
| | <img src="docs/images/anchor-0.5m.jpg" width="250" alt="Anchor 0.5 m"> | <img src="docs/images/anchor-1m.jpg" width="250" alt="Anchor 1 m"> | <img src="docs/images/anchor-1.5m.jpg" width="250" alt="Anchor 1.5 m"> |
| **Size** | 0.5 × 0.5 × 0.25 m | 1 × 1 × 0.25 m | 1.5 × 1.5 × 0.5 m |
| **To build** | 2 Steel Plate<br>1 Permanent Magnet<br>1 Construction Component | 6 Steel Plate<br>2 Permanent Magnet<br>2 Construction Component | 24 Steel Plate<br>6 Permanent Magnet<br>8 Construction Component |

As a rule of thumb, 20 kN carries one tonne on a planet.

### What the lights say

Winch and head show the same colour. A head that broke off stays dark.

<p align="center"><img src="docs/images/lights.jpg" width="100%" alt="The magnetic head in its light colours: white, cyan, blue, yellow, green, amber and red for switched off"></p>

| Light | Meaning |
|---|---|
| White | Passive: switched on, nothing else |
| Cyan | Armed: Attraction or Autolock is on, nothing in reach |
| Blue | Drawn in: being drawn to a surface |
| Yellow, blinking | Ready: Attraction is on and the head is ready to lock |
| Green | Locked, also without electricity |
| Amber, blinking | Overload warning: load at 85 % of the limit or more |
| Red, steady | Switched off |
| Red, blinking | Broken cable |
| Dark with a dim red blip | No electricity |

<sub>The cover and the block pictures in this chapter are renders of the game's model files.</sub>

## Install

**With the SE2 Plugin Loader:** get TetherWorks from [se2pl.dev/plugins/tetherworks](https://se2pl.dev/plugins/tetherworks) and start the game with the loader.

**By hand:**

1. Download [`SE2TetherWorks_v0.10.0.zip`](https://github.com/ChytilTomas/SE2TetherWorks/releases) and unzip it into a folder of its own.
2. Double-click `launch.cmd`. It finds the game through Steam and starts it with TetherWorks.
   If it cannot find Steam, run `.\find-game.ps1 -SteamDir "<folder with steam.exe>"` there once in PowerShell.

Prefer to start from Steam? Add this to the game's launch options: `-plugins:"C:\full\path\to\SE2TetherWorks.dll"`

Use either the loader or the ZIP, not both at the same time.

A plugin is code that runs with the same rights as the game. Install only plugins you trust.

> [!WARNING]
> **Keep a copy of your world.** Without TetherWorks a world still opens, but its winches and anchors are left out, and the game does not warn you. If you save it like that, they are gone for good.

**Update by hand:** unzip into a new folder and use its `launch.cmd`. **Uninstall:** delete the folder, after reading the warning above.

## First lift

1. Build a grid with a charged battery, a seat and a winch.
2. In the winch's control panel, switch on **Magnetic Attraction** and **Autolock**.
3. Put the winch's **Control** into the seat's toolbar. Left mouse button: cable out. Right: cable in.
4. Lower the head to within about 1 m of the load. It goes there by itself and locks.
5. Wind in. **Unlock** lets go.

## Controls

All of these are in the control panel. The buttons and settings also work from toolbars, block groups, timers and event controllers.

| Control | Effect |
|---|---|
| **Extend, Retract, Reverse, Stop** | Run the motor. The newest command counts |
| **Velocity, Control Velocity** | Speed for the buttons, and for Control by mouse |
| **Min Length, Max Length** | Where the motor stops |
| **Free Spool** | Lets the cable run out when something pulls it, up to Max Length. Any motor command ends it |
| **Magnetic Attraction** | Draws the free head to a surface in reach |
| **Autolock** | Locks as soon as the head sits properly |
| **Lock, Unlock, Switch Lock** | Lock by hand, let go, or change over |
| **Attachment Mode** | Prefer Anchors, Any Surface or Anchors Only |
| **Reset Cable** | Puts the cable back into the winch at once, if the head is unlocked and the cable is whole |

Event controllers can ask for: **Magnet Locked, Cable Broken, Cable Length, Cable Tension**.

The brake needs no electricity and closes by itself whenever the motor stops.

## Settings

`tetherworks.json` appears next to the plugin at the first start. Changes count within a second.

| Setting | Default | What it does |
|---|---|---|
| `SoundVolume` | 1 | Volume of the winches, 0 to 3 |
| `LockSounds` | `MagneticPlate` | Lock sounds: `MagneticPlate`, `Connector` or `None` |
| `CablesTakeDamage` | on | Shots, rockets and explosions cut cables |
| `WindStrength` | 1 | How strongly storms push cables, 0 to 5; 0 = not at all |
| `Light`, `Medium`, `Heavy` | | All values of the 1 m, 1.5 m and 3 m winch: strength, length, speed, power and more |
| `ShowReadings`, `TestKeys` | off | On-screen readings and test keys, for troubleshooting |

## Known limitations

This is an alpha. Please expect rough edges.

- Single player only.
- The head does not hold on to the grid its own winch stands on, except at an anchor.
- On terrain it holds only where the ground is flat enough for it, and it lets go when that ground is dug away.
- At most 32 cables can be out at once in a world; docked winches do not count. `MaxTethers` in the settings file changes that.
- Copies and blueprints keep a winch's settings, but start with the head docked.
- Cables pass through each other, themselves, wheels, loose items and seated players.
- The 3 m winch's cable jams after about ten turns around a small powered rotor. It sinks in, may break, and slows the game until you let go.
- A cable bent over more than about 20 edges costs noticeable performance. So does a long cable while it moves over rough ground and wreckage, or when a loose piece keeps rattling on it.
- A cable wound around wreckage that the winch drags against other wreckage can still go through it.
- The 1 m winch's cable can still fold sharply when it is let out fast onto one spot.
- Very fast ships or arms can make a cable jump or break early.
- Grinders and drills do not cut a cable.
- With DLSS a thin, fast cable leaves a faint trail. Far away, cables look thicker than they are.
- Building, repair and grinding costs were tested automatically, but not by hand in a Survival world.
- Blueprints lose their winches and anchors where TetherWorks is missing.
- Made for game version 4.1.1.97. A game update can break it.

## If something is wrong

TetherWorks writes its logs to `%APPDATA%\SpaceEngineers2\TetherWorks\`, the game to `%APPDATA%\SpaceEngineers2\Temp\Logs\`. Please add the newest TetherWorks log to a bug report, and look through it first: it can contain names from your world.

## Build from source

You need the .NET 9 SDK or newer and the game from Steam.

```
dotnet build SE2TetherWorks.csproj -c Release
```

`bin\Release` then holds the plugin with its blocks (`Mod`) and sounds (`audio`). Start the game with `-plugins:"C:\full\path\to\bin\Release\SE2TetherWorks.dll"`.

## Credits

Uses [Harmony](https://github.com/pardeike/Harmony) and parts of [Keen Software House's prototype toolkit](https://github.com/KeenSoftwareHouse/Se2PrototypeHubandSkill), both under the MIT licence. The winches' motor, brake and cable sounds are computed by this project's own scripts; the lock sounds are played from your installed game.

TetherWorks itself is under the [MIT licence](LICENSE). TetherWorks is an unofficial community prototype. It is not affiliated with or endorsed by Keen Software House.
