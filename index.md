---
layout: default
title: Home
---

# Project Introduction

The goal of the "Messy Room Competition" is to build an autonomous robot that can clean half of a 4ft x 4ft field better than its opponent. Each bot will start with ten 1in foam cubes on their side. In each match, the team with fewer cubes left on their side wins. The bots must be able to detect the black border of the mat, its starting half of the mat (blue or red), and be able to navigate and push cubes while avoiding collisions and out of bounds areas. 

The bots must be able to run autonomously using the onboard Arduino, with no wireless control, and no human control during the match. It must be able to sense the border and detect its own half of the mat from the opponent's, and must include a 3-second start up delay. Physical limits include an 8in x 8in starting size, must obtain power from five AA cells, use the parts from the Parallax kit, and remain in a budget under $45. Most importantly, the robot must include at least one unique mechanical feature. 

Our robot uses multiple sensors and one servo driven mechanism. The color sensor sits on the bottom of the bot and reads the starting home mat during the first 3 seconds after the startup delay. Two QTI sensors face down at the front to detect the black border. When either one sees it, the robot backs up and turns. An IR emitter-receiver pair extends out from the body and faces down to detect blocks. A front-facing ping sensor also looks for blocks. The code treats an object as a block only when the ping reads within 5 inches and the IR detects an object at the same time. 

The mechanical feature is a servo controlled blade with wings. When a block is detected, the servo opens the wings wider, widening the collection area so the robot can gather more blocks in one pass. The design covers the rules' requirements for sensing the border, identifying blocks, and including at least one unique mechanical feature. Since the wings only open on detection, the robot stays compact at its 8in x 8in starting size. 

## Projects 

- [My Project](final-project.html) - one-line description 
