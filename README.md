# Aisle Route

A Python simulation of A* routing and replanning in a warehouse. The site follows the three-page structure of the ENGR 1050 project template. The simulation, results and media are specific to this project.

## Reproduce the run

Run with Python 3.10 or newer. The default run uses the standard library only.

```sh
python3 code/warehouse.py
```

To regenerate the still images, install Matplotlib and provide an output directory. To regenerate the demo video as well, install FFmpeg with H.264 encoding and add `--video`.

```sh
python3 -m pip install matplotlib
python3 code/warehouse.py --media media --video
```

The three HTML pages are static. Open `index.html` locally or serve the directory with `python3 -m http.server 8000`. GitHub Pages can serve the same files directly from the root of the publishing branch.
