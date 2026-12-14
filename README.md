# Romi Term Project — Mecha17

**Project website:** [View the Romi Term Project portfolio](https://rfordemw.github.io/Romi-Term-Project/)

An autonomous Romi robot project for ME 4305 at Cal Poly SLO. The robot uses a line-sensor array, wheel encoders, an IMU, and a bump sensor to navigate a multi-stage track. The portfolio describes the strategy, task structure, control system, and demonstrations.

## Repository contents

- `index.html` — portfolio page.
- `style.css` — page styling.
- `assets/` — the robot photo, course roadmap, and task and state-machine diagrams.
- Project firmware files and supporting modules — see their locations in this repository.

## Firmware setup

This project uses MicroPython and the Nucleo/Romi hardware setup. Before handing off the repository, add the exact board and firmware versions, pin assignments, required driver and scheduler modules, line-sensor and IMU calibration steps, and startup instructions for your final robot. These details should match the code and hardware in this repository. The website files alone do not contain the full robot firmware.

## Website maintenance

The website is a static GitHub Pages site. Keep `index.html` and `style.css` at the publishing root and the images in the `assets` folder. Update the video placeholders, results, and diagrams to match the final demonstration and firmware before submission. To preview the website locally, open `index.html` in a browser.
