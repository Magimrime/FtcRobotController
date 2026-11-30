# Camera-driven autonomous: the plan

**FTC 33498, BIOBUZZ season.** Written 2026-11-21. This is a plan only: no robot code was changed.

Companion file: **`camera-auto-playbook.html`**. Double-click it to open it in any browser (it works offline). It animates the four example runs below on a top-down field, step by step, with what the robot and the camera are doing at each moment.

> **Every number in this plan is an estimate** taken from our Auto3 and Auto4 code. Nothing here has been timed or measured on the field yet. Things we still have to check are marked **?** in the pictures and listed in [What needs robot testing](#8-what-needs-robot-testing).

---

## The plan in one minute

1. **In AUTO, POLLEN only score when they TIP the HIVE (20 points each time).** Balls sitting in a CELL score nothing until the end of the match. So "keep shooting and score" really means: *tip our HIVE as many times as we can*, and every shot must go into the CELL that points **up**.
2. **The camera's main job is to answer two questions:** before a volley, *"Is the CELL I am about to shoot at pointing up?"*, and one second after a volley, *"Did the HIVE tip?"* The answers decide whether the robot drives to the other side or shoots on this side again.
3. **Free points first.** Auto3 ends pressed on the far wall, so by our reading it gets neither LEAVE (3) nor PARK (5). Backing off the wall into the LOADING ZONE is worth 8 points and needs no camera. Both robots doing it is 16, exactly the SWARM ranking-point threshold.
4. **The camera never makes things worse.** If it sees nothing, the robot does exactly what Auto3 does today. That is the safety net under every camera step.
5. **Hunting spilled POLLEN with the camera is a stretch goal.** The camera is on the back and tilted up, so it probably cannot see the floor near the robot. Build it last, if at all.

---

## 1. What scores in AUTO

From the competition manual, section 10, Table 10-2:

| What | AUTO points | How it is judged |
|---|---|---|
| **LEAVE** | 3 | At the end of AUTO the robot is **not touching the field wall**. |
| **PARK** | 5 | At the end of AUTO the robot is **at least partly in the LOADING ZONE**. |
| **HIVE TIP** | 20 each | The HIVE flips from one resting position to the other. Launching into the **upward** CELL is the only allowed way (rule G417). A tip finished before TELEOP counts as AUTO. |
| POLLEN or NECTAR left in a CELL | 0 in AUTO | 2 each, but only counted at the **end of the match**. |
| FLOWER, GARDEN | 0 in AUTO | TELEOP only. NECTAR may not go into a FLOWER before the last 60 s (G410). |

**Ranking points worth knowing:** SWARM needs LEAVE + PARK points of 16 or more for the alliance (two robots doing both in AUTO = 16; the manual text did not say whether TELEOP PARK also counts). POLLINATOR needs 4 TIPS in the match, POLLINATOR 2 needs 7.

**How the HIVE works** (sections 9.6 and 10.5.1): each alliance has its own HIVE in the middle of the field. A HIVE has two CELLS about 19 in. apart and rocks like a seesaw. One CELL points up, the other down. When enough POLLEN or NECTAR land in the upward CELL, it tips: that CELL goes down (and its contents fall out), and the other CELL comes up. **The manual does not say how many balls it takes.**

### Words used in this plan

| Word | Meaning |
|---|---|
| **near CELL** | The CELL of our HIVE that is closer to our start wall. Red: RED AUDIENCE, tags 34 to 37. Blue: BLUE SCORING, tags 42 to 45. Our code assumes this one points up at the start. |
| **far CELL** | The other CELL of our HIVE. Red: RED SCORING, tags 30 to 33. Blue: BLUE AUDIENCE, tags 38 to 41. |
| **volley** | One load of up to 4 POLLEN, shot with one turn of the siphon. |
| **tip check** | Looking at the CELL with the camera about a second after a volley, to see whether the HIVE tipped. |
| **slot** | One of the Limelight's numbered settings (pipelines). The camera runs one slot at a time: slot 1 finds AprilTags, slots 2 to 4 find yellow, red and blue balls. |

The pictures are drawn for the **red** alliance. Blue is the same field turned half a turn, which is how Auto3 and Auto4 already handle it.

---

## 2. What we already have

| File | What it does today | Camera | Tested on the robot? |
|---|---|---|---|
| **Auto3** | Shoot 4, collect the GARDEN, home along the wall, cross under the HIVE, turn around, press on the far wall, shoot 4. | Before each volley it reads the CELL's tags and turns a little if the aim is more than 2.5° off. No tags: it shoots the way it stands. | Not as far as we know. |
| **Auto4** | Hunts 4 POLLEN with the camera, then aims at the HIVE tags, sets the flywheel RPM from the distance and shoots. | Ball finding from the video picture; tags for aim, distance and position. | No. |
| **Camera Detection** | Test OpMode that only looks: HIVE tags, yellow POLLEN, red and blue NECTAR. | Slots 1 to 4. | Being tested now. Red-side tags were not detected in the last test (see [Risks](#7-risks-and-weak-points)). |

**The new auto should start from Auto3**, because its route already works around the HIVE and its tag aim is the part we need. We suggest building it as a new OpMode (say **Auto5**) so Auto3 stays as a known fallback.

---

## 3. Plan A: the route

![Plan A route on the field](img/field-route.png)

1. **Aim and shoot 4** into the near CELL from the start spot. The camera reads the near CELL's tags: is it up, how far, how many degrees off.
2. **Tip check, then collect the GARDEN.** One second after the volley the camera looks again. Tipped: drive one motion into the GARDEN corner with the intake on, then slide home along the wall.
3. **Cross under the HIVE** launcher first (Auto3's GREEN path) and stop about 14 in. from the far wall.
4. **Turn around, press on the far wall, aim and shoot 4** into the far CELL, which is up now. Tip check again.
5. **Park:** back a few inches off the wall and slide into the LOADING ZONE. Stop without touching any wall.

The far wall is the "opposite side" here. **The robot never enters the other alliance's half** (columns D, E, F for red). Rule G402 makes that a MAJOR FOUL in AUTO. Auto4 already keeps the robot's middle left of x = 62 in.

**Why drive all the way round for the second volley?** After the first TIP the far CELL points up. From our start spot the shot would have to fly over the near CELL, and launching into the bottom or side of a CELL on purpose breaks rule G417. From the far wall the far CELL is exactly as far away as the near CELL was at the start (about 53.5 in.), so the same RPM and the same aim work. Whether we can reach the far CELL from our own side is test T7.

---

## 4. The decisions

The robot follows Plan A unless the camera says otherwise. This is the whole decision chart:

```mermaid
flowchart TD
    START(["START: 4 POLLEN loaded,<br/>front on our wall"]) --> AIM1
    AIM1{"Camera: is the<br/>near CELL up?"}
    AIM1 -->|"yes, or no answer"| SHOOT1["Aim on the tags,<br/>shoot 4"]
    AIM1 -->|"no, the far CELL is up<br/>(partner tipped it)"| CROSS0["Cross under the HIVE,<br/>turn, press the far wall"]
    CROSS0 --> SHOOTF0["Aim, shoot 4<br/>into the far CELL"] --> PARK
    SHOOT1 --> CHECK1{"1 s later:<br/>did the HIVE tip?"}
    CHECK1 -->|"yes, or no answer"| GARDEN1["Collect the GARDEN,<br/>home along the wall"]
    CHECK1 -->|"no"| GARDEN2["Collect the GARDEN,<br/>home along the wall"]
    GARDEN1 --> CROSS["Cross under the HIVE,<br/>turn, press the far wall"]
    CROSS --> AIM2{"Camera: is the<br/>far CELL up?"}
    AIM2 -->|"yes, or no answer"| SHOOT2["Aim, shoot 4<br/>into the far CELL"]
    AIM2 -->|"no"| PARK
    SHOOT2 --> PARK
    GARDEN2 --> AIM3{"Camera: is the near<br/>CELL still up?"}
    AIM3 -->|"yes, or no answer"| SHOOT3["Aim, shoot 4 into<br/>the near CELL again"] --> PARK
    AIM3 -->|"no, it tipped late"| CROSS
    PARK(["PARK: off the wall,<br/>in the LOADING ZONE"])
    CLOCK[["Clock rule, every loop:<br/>too little time left, go PARK now"]] -.-> PARK
```

Three rules sit under the whole chart:

- **"No answer" always means: do what Auto3 does.** A camera problem must never stop the robot or make it do something new.
- **The clock rule.** Every loop the robot compares the time left with the time it needs to park (about 3 s from the far wall, plus 1 s spare). When it gets close, it drops whatever it is doing and parks.
- **Wait before driving under the HIVE.** The tip check's one-second wait also keeps the robot from driving under a HIVE that is still dropping balls. Rule G409 forbids catching pieces released by a TIP.

![The tip check, before and after](img/tip-check.png)

**What "tipped" looks like to the camera is still a guess.** The tags are stuck on the **bottom** of each CELL, facing down. When a CELL tips down, its bottom turns away, so we expect its tags to tilt, move or disappear, and the other CELL's tags to show up instead. The Limelight also reports each tag's 3D angle, which may be the cleanest signal. Test T3 finds out which one works.

---

## 5. How the camera is used, step by step

| Step | Slot | What it reads | What it decides | If there is no answer |
|---|---|---|---|---|
| Aim 1 | 1 (tags) | Near CELL tags: seen? tilted? how far, how many degrees off | Shoot here, or cross first if the far CELL is up | Shoot the way it stands (Auto3 today) |
| Tip check 1 | 1 (tags) | The same CELL again | Cross (tipped) or reload and shoot here again (not tipped) | Assume it tipped |
| Collect GARDEN | none | | The GARDEN POLLEN always start in the same place | |
| Home along the wall | 1 (tags), later | Tags passing through the picture | Correct the position (build step 3) | The wall press resets it anyway |
| Cross under the HIVE | none | Tags are too close and too steep under the HIVE | | |
| Aim 2 | 1 (tags) | Far CELL tags | Shoot, or park and keep the POLLEN for TeleOp | Shoot the way it stands |
| Tip check 2 | 1 (tags) | The same CELL again | Only for the screen: it parks either way | |
| Hunt (stretch) | 2 (yellow), 3 or 4 | Balls behind the robot | Which line to sweep | No hunt, park |

### Camera facts that shape the plan

- **The camera is on the back, next to the launcher.** So it faces the HIVE whenever the robot is about to shoot (good for aiming), and it faces away from anything the intake is about to eat (bad for collecting).
- **One slot at a time.** Tags (slot 1) and yellow balls (slot 2) cannot be found in the same picture.
- **Switching slots makes the program wait.** `pipelineSwitch()` is a blocking call to the camera; the SDK allows it up to 15 s in the worst case. Only switch while standing still, and give up if it takes longer than about 1.5 s (test T8).
- **Only trust a picture from a robot that is standing still.** Auto4 already stands for 0.4 s before it looks. Auto3 stands 0.15 s and then looks for 0.3 s.
- **The tags are on a part that moves.** A CELL's tags are a good landmark for the robot's position only while we know which way the HIVE is tipped. The walls stay our main position reset.
- **Auto3, Auto4 and Camera Detection all write their own numbers to the camera at every INIT** (exposure, gain, tag size). Tuning done on the Limelight web page is overwritten. Keep the numbers the same in every file.

![Side view of the camera at the start spot](img/camera-side-view.png)

The side view uses the **guessed** camera mount from our code (8 in. up, 8 in. behind the middle, tilted 15° up). If those guesses are close:

- The tags are about 31 in. up and face **down**, so from the start spot the camera sees them **almost edge-on**, about 64° from straight on. Small, steep tags are hard to detect. This matches what the red-tag thread found.
- **Closer than about 39 in.**, the tags leave the top of the picture. So the robot must aim from roughly 40 to 90 in. away.
- **The floor only comes into the picture about 76 in. (6 ft) behind the camera.** A POLLEN closer than that is below the picture. This is the main reason the hunt is a stretch goal.

Measuring the real mount (test T1) changes all three numbers.

---

## 6. Four example runs

These are the four runs in the animated page. Open `camera-auto-playbook.html` to watch them second by second.

![The four example runs at the end of AUTO](img/four-runs.png)

| Run | What happens | AUTO points (estimate) | Finishes at | Auto3 today, same situation |
|---|---|---|---|---|
| **Plan A** | Both volleys tip the HIVE. Two tip checks say yes. | **48** (2 TIPS, LEAVE, PARK) | 25.7 s | 40 (2 TIPS, but it ends on the wall) |
| **No tip** | One ball bounces out; 3 are not enough. The tip check says "not tipped", so the robot collects the GARDEN and shoots the **same** CELL again, which tips it. Then it parks around the HIVE frame. | **28** (1 TIP, LEAVE, PARK) | 22.5 s | 0 (its second volley goes at the far CELL, which points down) |
| **No camera** | The camera sees nothing. The robot runs the plan blind and still parks. | **48** if the HIVE really tips, less if not | 23.9 s | 40 |
| **Hunt** (stretch) | The GARDEN is empty. The robot looks for the POLLEN the first TIP spilled, sweeps over 3 of them, crosses intake first and shoots 3. Three were not enough to tip the empty far CELL. | **28**, plus 3 POLLEN waiting in the far CELL for TeleOp | 21.3 s | not possible |

What the runs show:

- **When everything goes right, the camera adds nothing.** Plan A and No camera score the same. The camera pays off when something goes wrong: in the No tip run it is worth 20 points.
- **Spare time is the safety margin.** Plan A has about 4 s spare. One slow step (a stuck wheel, a long camera switch) eats it, which is why the clock rule matters.
- **The hunt is slow and blind.** The camera sees one slice of the floor, then the robot has to turn around to eat, and from then on it works from memory.

![The hunt look](img/hunt-look.png)

### Time budget for Plan A

```mermaid
gantt
    title Plan A, 30 s of AUTO (estimates)
    dateFormat X
    axisFormat %S s
    section Our side
    Aim 1, tags              :a1, 0, 2s
    Shoot 4                  :a2, after a1, 2600ms
    Did it tip?              :crit, a3, after a2, 1s
    Collect the GARDEN       :a4, after a3, 4s
    Home along the wall      :a5, after a4, 2500ms
    section Cross
    Under the HIVE           :a6, after a5, 4s
    Turn and press the wall  :a7, after a6, 2s
    section Far side
    Aim 2, tags              :a8, after a7, 1s
    Shoot 4                  :a9, after a8, 2600ms
    Did it tip?              :crit, a10, after a9, 1s
    Park                     :a11, after a10, 3s
    Spare                    :done, a12, after a11, 4300ms
```

| Step | Seconds | Where the number comes from |
|---|---|---|
| Aim 1 (flywheel spins up meanwhile) | 2.0 | Auto3 waits up to 2 s for the flywheel |
| Shoot 4 | 2.6 | Auto3: 1.75 siphon turns at a guessed 1.5 s per turn |
| Tip check | 1.0 | new |
| Collect the GARDEN | 4.0 | Auto3's driving estimate |
| Home along the wall | 2.5 | Auto3's driving estimate |
| Cross under the HIVE | 4.0 | Auto3's driving estimate |
| Turn around, press the far wall | 2.0 | Auto3 |
| Aim 2 | 1.0 | Auto3: about 0.5 s per look, more if it turns |
| Shoot 4 | 2.6 | as above |
| Tip check | 1.0 | new |
| Park | 3.0 | new, depends on where the LOADING ZONE really is |
| **Total** | **25.7** | **4.3 s spare** |

Auto3's own comment says its driving takes about 13 s in all; the four driving rows above add up to 12.5 s. Test T6 replaces all of this with real times.

---

## 7. Risks and weak points

**Fallbacks** (what happens when a step fails):

| What goes wrong | What the robot does |
|---|---|
| No Limelight, no pictures, or no tags | Runs like Auto3 plus the park. The INIT screen already says so, so the drive team knows before the match. |
| The CELL we are about to shoot does not point up | Does not shoot there. Near CELL at the start: cross first. Far CELL: park and keep the POLLEN for TeleOp. |
| The HIVE did not tip after a volley | Collects the GARDEN and shoots the same CELL again from the same spot. |
| Blocked while driving (robot, wall, balls) | Skips the rest of that path and goes on from where it really is (Auto3 already does this). |
| Camera slot switch takes too long | Gives up the camera step, carries on as if there were no answer. |
| Time is running out | The clock rule: park now. |

**Weak points we know about:**

1. **Red-side tags were not detected in the last test.** When we are red, our own HIVE is the red one, so every camera step in this plan depends on it. The thread "Fix red tags not detected" found the camera itself misses small, steep tags (not a code filter), changed a camera setting in Camera Detection and installed it. That fix is not tested yet. Until it works, a red-alliance Auto5 runs the "No camera" way.
2. **The tags are seen almost edge-on** (about 64° at the start spot, with the guessed mount). They may also be hard to read after a TIP, which is exactly when we need them.
3. **How many POLLEN tip a CELL is unknown**, and the two CELLS start differently: the near CELL already holds 3 NECTAR, the far one is empty.
4. **Where the pieces land after a TIP is unknown.** If they land on the path under the HIVE, the robot drives backward over balls. The camera faces the way the robot drives there, so it could spot them and take the path around the frame instead (build step 3, needs a floor view).
5. **Odometry drifts.** The robot has no dead-wheel pods, and Auto3 drives at full power with no ramp, so the wheels slip. The wall presses fix the position; tags help only when the HIVE state is known.
6. **Our partner can change the HIVE.** Our partner shoots at the same HIVE. That is why the camera checks "is this CELL up?" before every volley, not only after.
7. **Rules to keep in mind in AUTO:**
   - G402: stay on our half (columns A, B, C for red). MAJOR FOUL.
   - G407: never control more than 4 pieces at once. If the intake runs while the robot already holds 4, a 5th piece (or a NECTAR) is a problem.
   - G408: never control the other alliance's NECTAR. Auto4 lumps red and blue together; Camera Detection can tell them apart.
   - G409: do not catch pieces falling from a TIP, and do not wait under the HIVE for one.
   - G417: shoot only into the CELL that points up; do not push the HIVE.
   - G403: stop moving when AUTO ends.
8. **All times are estimates.** One slow step can cost the park.

---

## 8. What needs robot testing

In this order. Each test is short and needs no new auto code. Write the results down; the plan changes with them.

| # | Test | How | Write down |
|---|---|---|---|
| T1 | **Measure the camera mount** | Tape measure and a phone angle app | Height of the lens, distance behind the robot's middle, tilt. Put them in `CAMERA_HEIGHT`, `CAMERA_BACK`, `CAMERA_PITCH` (Auto3, Auto4, Camera Detection) |
| T2 | **Red tags after the fix** | Camera Detection, robot on the start spot, both alliances | Does the HIVE TAGS line name our CELL with 4 tags at about 53 in.? |
| T3 | **What "tipped" looks like** | Tip the HIVE by hand. Camera Detection from both shooting spots, HIVE in each position | For each CELL: seen or not, how many tags, distance, sideways angle |
| T4 | **How many POLLEN tip each CELL** | Launch one at a time from the start spot. Near CELL (with its 3 NECTAR), then the far CELL (empty) | The count for each, 3 tries each |
| T5 | **Where the pieces land after a TIP** | Film from above, 5 tips | The tiles where POLLEN and NECTAR stop |
| T6 | **Real times** | Run Auto3 on the field with a stopwatch (or put the clock on the screen) | Seconds for each step |
| T7 | **Can we reach the far CELL from our side?** | Try RPMs from the start spot and from a spot a bit closer | Hits out of 4 at each RPM |
| T8 | **Slot switch time** | Camera Detection, hold on TAGS then switch to YELLOW | How long until yellow results arrive |
| T9 | **How close can the camera see the floor?** | POLLEN at 2, 4, 6 and 8 ft behind the robot | Which ones Camera Detection finds |
| T10 | **LOADING ZONE and LEAVE** | Field drawings (manual figures 9-2, 9-3, 10-7) and the real field | Where our LOADING ZONE is; does the robot need to be fully off every wall |

---

## 9. Build order

```mermaid
flowchart LR
    P0["Step 0<br/>Measure and test<br/>T1 to T10"] --> P1["Step 1<br/>Free points<br/>park + clock rule"]
    P1 --> P2["Step 2<br/>The tip check<br/>and the decision chart"]
    P2 --> P3["Step 3<br/>Smarter driving<br/>tag position fixes,<br/>path around spilled balls"]
    P3 -.-> P4["Step 4, stretch<br/>Hunt spilled POLLEN"]
```

| Step | What we build | Needs | Worth |
|---|---|---|---|
| **0** | Nothing. Run the tests above. | Camera Detection, Auto3, a tape measure | Every later number |
| **1** | **Auto5** = a copy of Auto3, plus: after the last volley back off the wall and park; the clock rule; the time and the step on the screen. | T6, T10 | About 8 points, no camera needed |
| **2** | The two camera questions (is it up, did it tip) and the decision chart in section 4. Uses Auto3's existing tag code. | T2, T3, T4 | About 20 points whenever a volley fails to tip or the partner tips first |
| **3** | Position fixes from the tags when the HIVE state is known; choose the path around the frame when balls lie under the HIVE; shoot the far CELL from our side if T7 says we can. | T5, T7, T9 | Time saved, fewer stuck runs |
| **4** | The hunt: one look with the yellow slot, one blind sweep. Uses `CameraDetection.findBlobs`. Probably needs a different camera tilt, a tilt servo, or a second camera on the intake side. | T8, T9, a camera decision | Some POLLEN for TeleOp; rarely an extra TIP in AUTO |

Keep each step in its own build that is tested on the field before the next one starts. If a step does not work by the next event, Auto5 without it is still better than Auto3.

---

## 10. Open questions for Jin

None of these block step 0. Answers change the plan.

1. **Which CELL of our HIVE points up at the start of a match?** The code assumes the near one (red: RED AUDIENCE).
2. Have you already seen **how many POLLEN** it takes to tip a CELL?
3. Where exactly are **our LOADING ZONE and the FLOWERS** on the real field? The pictures mark them with **?**.
4. Has **Auto3 run on the field** yet? What happened, and how long did it take?
5. What does our usual **alliance partner** do in AUTO? If they take the GARDEN, we need another POLLEN source.
6. Would you **change the camera mount** (a tilt servo, or a second camera on the intake side) for the hunt, or leave the hunt off the list?
7. Build the new auto as **Auto5** and keep Auto3 as the fallback, or change Auto3 itself?
8. Should this plan go into the **GitHub repo** for the team, or stay as files?

---

## Sources

- Competition manual, section 9 (Arena): https://ftc-resources.firstinspires.org/ftc/game/manual-09
- Competition manual, section 10 (Game details and scoring, Table 10-2): https://ftc-resources.firstinspires.org/ftc/game/manual-10
- Competition manual, section 11 (Game rules G402 to G427): https://ftc-resources.firstinspires.org/ftc/game/manual-11
- Team Updates (HIVE height): https://ftc-resources.firstinspires.org/ftc/game/tu-combined
- Our code as of 2026-11-18: `Auto3.java`, `Auto4.java`, `CameraDetection.java` (local, not on GitHub yet)
- The animated page and the pictures in `img/` are drawn by the same small program from the positions in Auto3 and Auto4.
