---
layout: default
---

# Mechatronics Final Report

The goal of the "Messy Room Competition" is to build an autonomous robot that can clean half of a 4ft x 4ft field better than its opponent. Each bot will start with ten 1in foam cubes on their side. In each match, the team with fewer cubes left on their side wins. The bots must be able to detect the black border of the mat, its starting half of the mat (blue or red), and be able to navigate and push cubes while avoiding collisions and out of bounds areas. 

The bots must be able to run autonomously using the onboard Arduino, with no wireless control, and no human control during the match. It must be able to sense the border and detect its own half of the mat from the opponent's, and must include a 3-second start up delay. Physical limits include an 8in x 8in starting size, must obtain power from five AA cells, use the parts from the Parallax kit, and remain in a budget under $45. Most importantly, the robot must include at least one unique mechanical feature. 

Our robot uses multiple sensors and one servo driven mechanism. The color sensor sits on the bottom of the bot and reads the starting home mat during the first 3 seconds after the startup delay. Two QTI sensors face down at the front to detect the black border. When either one sees it, the robot backs up and turns. An IR emitter-receiver pair extends out from the body and faces down to detect blocks. A front-facing ping sensor also looks for blocks. The code treats an object as a block only when the ping reads within 4 inches and the IR detects an object at the same time. 

The mechanical feature is a servo controlled blade with wings. When a block is detected, the servo opens the wings wider, widening the collection area so the robot can gather more blocks in one pass. The design covers the rules' requirements for sensing the border, identifying blocks, and including at least one unique mechanical feature. Since the wings only open on detection, the robot stays compact at its 8in x 8in starting size. 

# System Overview

## Software and Electrical

The robot runs in a fixed sequence. During the 3-second prep, setup() reads the home mat with the color sensor and records whether it is red or blue. It then calibrates the IR sensor on the open floor, and only then starts the 60 second match clock. Once the clock starts, loop() runs over and over, checking sensors and making decisions without every pausing the robot. The main loop checks the QTI border sensors first, so the border detection always takes priority. If either QTI detects the border, the robot enters the "escape routine", where it backs up for 1 second and turns 180 degrees. Next, the loop reads the color sensor every 150 ms. Using a red to blue ratio the robot determines whether it is on the home mat, opponent's mat, or the border, using these sequences to move around the field. 

The IR and ping sensors work together for block detection. While searching, the IR sensor takes rapid readings and compares them to a calibrated floor so a block must raise a single above the threshold to be detected. Then, the code checks the ping sensor and checks that the echo returns within 4 inches (BLOCK_INCHES = 4). If both agree, the robot counts a grab, drives forward to collect the block. 

In regard to the wing opening sequence, the ping works on its own. The ping range for the wing sequence is set to detect a block under 6 inches for the wings to start to expand. Once this is satisfied the servo motor begins to move to open the wings. The IR and ping only need to agree to trigger a "grab" in the code. 

The following shows the sections of code that demonstrate how the sensors connect: 

```python
# ---------------------------------------------------------------
# SETUP: runs once at power-on. Everything before startMatchClock()
# is "free time" and does not count against the 60 s match.
# ---------------------------------------------------------------
void setup() {
  # ... pin setup omitted ...

  delay(300);
  calibrateHome();    # Color sensor: reads home mat for 3 s and stores
                      # whether home is RED or BLUE. This is the reference
                      # the robot uses later to recognize its own mat.

  servoWing.attach(WING_SIG, WING_US_0DEG, WING_US_180DEG);
  wingWriteUs(WING_CLOSED_US);   # Park the wing closed before anything else moves

  calibrateIR();      # IR sensor: reads the open floor 5 times and sets a
                      # threshold just above it. Anything brighter = object.

  startMatchClock();  # t = 0. The 60 s match timer starts here, not at power-on.
  armAtMs = millis() + START_MS;   # Border sensing waits 900 ms after GO
}

# ---------------------------------------------------------------
# LOOP: runs continuously. Order of checks = priority.
# ---------------------------------------------------------------
void loop() {
  if (finished) return;
  if (timeUp()) { finish(); return; }   # 60 s is up: stop and report

  wingUpdate();      # Advance the wing timer (open, hold, close, pause).
                     # Never blocks, so driving continues during the wing motion.
  motionUpdate();    # Advance the wheel queue (drive for X ms, then next step)

  # 1st priority: QTI border sensors. Black line = escape immediately.
  if (borderArmed && atBorder()) {
    if (state != ST_ESCAPE) beginEscape();   # Back up 1 s, turn 180 degrees
    return;
  }

  # Every 150 ms: read the color sensor to see which mat we are on.
  if ((state == ST_OUT || state == ST_DELIVER || state == ST_RETURN) &&
      now - lastColor >= MAT_CHECK_MS) {
    int mm = classifyMat();   # 1 = away (opponent) mat, -1 = home mat, 0 = neither
    # ... counts hits to confirm the mat before changing state ...
  }

  # IR hunt: only while searching (ST_OUT) and IR is not suppressed on mats.
  if (state == ST_OUT && !irSuppressed && now - lastScan >= IR_SCAN_GAP) {
    int hit = scanIR();      # IR returns 2 after two consecutive hits above threshold

    if (hit >= 2) {
      # The IR says "something is there." Ask the ping to confirm distance.
      unsigned long echoUs = pingEchoUs();

      # Block = ping echo within 4 inches. Both sensors must agree.
      if (echoUs > 0 && echoUs <= BLOCK_INCHES * PING_INCH_US) {
        grabCount++;
        regrabBlockedUntil = millis() + REGRAB_SUPPRESS_MS; # Don't re-grab same block
        wingStart();                         # Open the wings (async, non-blocking)
        clearQueue();
        enqueue(DRIVE_PCT, DRIVE_PCT, GRAB_MS);   # Drive forward to scoop the block
        state = ST_GRAB;
        return;
      }
      irHits = 0;   # IR saw something, ping didn't agree: not a block, reset
    }
  }

  # Ping-only wing trigger: opens the wings when anything is within 6 inches
  # while the wings are closed and the robot is searching.
  if (WING_AUTO_FROM_PING && wingState == WING_IDLE && state == ST_OUT &&
      now - lastWingPing >= WING_SCAN_MS) {
    lastWingPing = now;
    if (pingGatedUs() > 0) wingStart();
  }

  # State machine: pick what to do next based on the current state.
  switch (state) {
    case ST_OUT:     /* drive forward, slow down (crawl) if IR is seeing something */ break;
    case ST_GRAB:    if (queueDone) beginDeliver(); break;  # Grab done -> go to away mat
    case ST_DELIVER: /* drive until away mat confirmed, or give up after 4 s */ break;
    case ST_PUSH:    /* forward 1 s max, reverse 2 s, turn 180 */ break;
    case ST_RETURN:  /* drive forward until home mat is read again */ break;
    case ST_ESCAPE:  /* after backing up, return to search, or retry up to 3 times */ break;
  }
}

# ---------------------------------------------------------------
# WING SEQUENCER: runs on its own timer, independent of driving.
# closed (1520 us) -> open (720 us) -> hold 5 s -> close -> pause 1 s
# ---------------------------------------------------------------
void wingUpdate() {
  if (wingState == WING_IDLE) return;     # Not moving: nothing to do
  unsigned long el = millis() - wingPhaseStart;   # Time spent in this phase

  switch (wingState) {
    case WING_OPENING:   # Wait for the servo to finish its 312 ms swing
      if (el >= WING_SLEW_MS) { wingState = WING_HOLDING; wingPhaseStart = millis(); }
      break;
    case WING_HOLDING:   # Keep wings wide for 5 s to collect blocks
      if (el >= WING_HOLD_MS) { wingWriteUs(WING_CLOSED_US); wingState = WING_CLOSING; wingPhaseStart = millis(); }
      break;
    case WING_CLOSING:   # Wait for the wing to finish closing
      if (el >= WING_SLEW_MS) { wingState = WING_PAUSING; wingPhaseStart = millis(); }
      break;
    case WING_PAUSING:   # 1 s rest, then the wing can be triggered again
      if (el >= WING_PAUSE_MS) wingState = WING_IDLE;
      break;
  }
}
```
## Mechanical

My partner did an excellent job drafting the initial model of the hinge movement. This model allowed for rotational movement that translated to linear movement. This rotary-to-linear hinge is the core idea and is the part that was kept in the final design as shown in the figures below. The center arm is printed onto a circular clamp that holds tightly to the 4-pronged blade that came with the Parallax kit. This blade was then mounted to the servo motor. Two other arms connected to the middle arm and worked as linkages. These linkages allowed for smooth transitions from circular to linear movement allowing for the wings to expand when the motor turned clock-wise with respect to a top view of the design. The following image is the final design used for the robot. 

<p align="center">
<img width="500" height="500" style="object-fit: cover:" alt="IMG_20261211_195328857" src="https://github.com/user-attachments/assets/3d5277f1-3358-4f73-a447-0f7ca736d843" />
</p>

## Design and Development Process

### Team Workflow:

The team divided responsibilities by role. My partner created the initial designs, and I finalized them. We decided on this since I had access to a personal 3D printer, which made it faster to fine-tune dimensions and components when needed. 

### Baseline Design:

My partners initial design established the core mechanism, including:
- A rotary-to-linear hinge
- Wings connected to a center blade
This design was the core foundation for the final version.

### Design Changes: 

| Issue | Original Design | Revised Design |
|-------|-----------------|----------------|
| Blade Retention | Blades opened sideways with no connection to the center blade, so they fell under gravity when printed | Each wing has a cavity that the center blade slides into and out of freely | 
| Hinge-to-motor Attachment | The middle hinge was screwed directly into the servo, but the available screws did not fit | A clamp joins the hinge to the motor |
| Motor to Chassis Attachment | Not addressed in the original design | A bracket with oversized screw holes secured the motor. An oval extrusion acted as a slot that seats the assembly snugly into the chassis |
| PING Sensor Mounting | Taped to the front of the blade. The tape failed, causing the sensor to fall and produce inconsistent readings. The setup was also visually unappealing. | A dedicated slot holds the sensor in place and can be screwed in. |

<p align="center">
<img width="562" height="329" alt="blade" src="https://github.com/user-attachments/assets/fcaf07c0-d33c-436b-aeb1-eafe06c1c463" />
</p>

<p align="center">
<img width="562" height="329" alt="Final Blade Assembly" src="https://github.com/user-attachments/assets/cff09192-0a52-4de4-a1d3-a9167c243334" />
</p>

<p align="center">
<img width="562" height="329" alt="Hinge Assembly" src="https://github.com/user-attachments/assets/c662d8ce-dc95-4ca9-b7b9-8e853cc20317" />
</p>

<p align="center">
<img width="562" height="329" alt="Hinge" src="https://github.com/user-attachments/assets/7700ae9b-3c6d-44e2-9b36-1f2a0c7904d2" />
</p>

### Finalization Process: 
Each part was dimensioned incrementally:
1. Printed a test slot sized for the PING sensor.
2. Printed a test slot sized for the motor.
3. Combined the two in an assembly and printed them together.
4. Repeated this process for each subsequent component until the full assembly was complete.

 This approach prevented a single failed print from wasting hours of work. Printing the full design at once would have risked discovering a dimensional error of only a few millimeters after the entire part was finished. 

## Sensing and Control Strategy 
The work was split the same way as the mechanical design. My partner wrote the code for each sensor, and I unified them into a single system.

### Motion Control:
I handled the motion first. I tested the continous servo motors in different configureations to see how their orientation affected behavior. We settled on a front-facing motor layout. I then calibrated:
- The spin direction ecah motoro needed to drive the robot forward.
- The speed needed for each individual motor in order to travel in a straight line.

### Sensor Calibration: 
After receiving my partner's base code for the color, IR, and PING sensors, I calibrated each one for gameplay:
- **Color Sensor**: Calibrated during lecture to identify which side of the mat is our home mat.
- **IR and Ping Sensors**: Calibrated to work together to detect a block. When both confirm a block, the robot signals the wing servo to open the wings and run.

### Approach: 
As with the mechanical design, I started small, validating each component individually with my partners help, then scaled up to a final unified program. 
 
## Testing and Performance
### During the Competition:
- **Working**: The robot identified the mat color to determine its home base, and detected the black borders to turn around.
- **Failure**: The blades did not open correctly, due to an issue with the original design.

### After the Competition:
- We switched to the final blade design which worked reliably.

### Demonstrated Sequence:
1. **Start Delay**: The robot reads the mat color to determine its side.
2. **Block Detection**: The IR and PING sensors detect the block.
3. **Capture**: The wings open wide to take the block.
4. **Return**: The robot carries the block to the opposite side and returns when it detects the black border.

https://github.com/user-attachments/assets/38c23491-5d62-4de3-94a8-1d549beeacc1

## Reflection
### Summary:
- **Blade Failure**: The main problem at the competition. The blade was fixed after the event using the final design, and it worked as shown in the above video. 

- **Color Sensor Failure**: The robot was meant to drive into the opposing side for a few seconds, then stop to keep blocks from sliding off the mat. During the matches it went all the way into the opposing side. The sensor worked correctly during calibration, as seen below, and only once in a random match.

## Suspected Cause
The team could not confirm the cause. The most likely explanation is the sensor's position. It was taped to the bottom of the bracket instead of being securely screwed in, so its height or angle my have changed between runs. 



https://github.com/user-attachments/assets/6899aea6-1df7-45f5-a28b-df50db7cded1


