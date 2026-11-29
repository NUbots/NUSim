# Team logos

`<team number>.png` here is that team's logo (team numbers as in the GameController's `teams.yaml`). The simulator
paints it on the front of the team's jerseys, above the player number. Without one the front shows the team's name.

A PNG with transparency (RGBA) works best: transparent pixels show the jersey colour. Any size; it is scaled to fit.
The logos are read when the simulator starts.

`1.png` (NUbots), `5.png` (B-Human) and `14.png` (HTWK Robots) are from the RoboCup SPL GameController
(https://github.com/RoboCup-SPL/GameController, `resources/config/`, commit 7194909, MIT), scaled down to 512 px. The
SPL's team numbers for these teams match the Humanoid League GameController's `teams.yaml`.
