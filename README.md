# UAV course: simulation and website

Autonomous Aerial Sensing, ME 4080 / 8243.

```
module2/sim/    Gazebo/PX4 simulation of Module 2, see module2/sim/README.md
tools/
  cascade-pid-bench/            Browser quadcopter simulator
  hover-endurance-calculator/   Browser calculator for hover endurance
site/           Course website (GitHub Pages), see site/README.md
.github/        Pages deploy workflow
```

Setting up a laptop: [module2/sim/setup/LAPTOP_SETUP.md](module2/sim/setup/LAPTOP_SETUP.md)

## Running the browser tools locally

Open `tools/<tool>/index.html` in a browser, or serve the folder:

```
python3 -m http.server 8000
```

then visit `http://localhost:8000/tools/cascade-pid-bench/`.
