# Still: web control page

`index.html` is a single self-contained page (the 3D model is embedded in it). Open it from any
static server, or serve it from the ESP32. Tabs: Home, Patterns, Studio, Machine, Light, Sound, Connect.
The URL hash picks the tab, e.g. `index.html#machine`.

Preview locally (from `zen_garden/`):

```powershell
python -m http.server 8765 --directory web
```

## Machine tab (3D)

Built from `../cad/Zen_Garden_Two_Stepper_Complete.step`. three.js loads from a CDN, so the
first visit needs internet. Link 1 turns about the shoulder axis (motor A, belt A), link 2 + magnet turn
about the elbow (motor B through belts B and C; link 2’s absolute angle follows motor B), and the ball follows the magnet. Drive pulleys spin as the arm moves (belts assumed 1:1). Link lengths and θ2 limits are the constants
`L1`, `L2`, `T2MIN`, `T2MAX` at the top of the script; keep them in step with `config.json`.

After changing the CAD, export a new STEP and re-embed it:

```powershell
cd web/tools; npm install; node step_to_mesh.js ..\..\cad\Zen_Garden_Two_Stepper_Complete.step
```

Moving parts are found by name (`B_link1…`, `B_link2…`, `…magnet…`, `REF_pulley_motorA/motorB/centre_*/elbow_E`, `REF_belt_C`), so keep
those names in Onshape.

## Sound tab

Soundscapes are synthesised in the browser (nothing to download). "Garden speaker" sends
`POST /api/sound` so the ESP32 can play them on the JBL; the microphone can be this device's or the
garden's (`GET /api/mic` → `{"level": 0..1}`). The level-to-drawing bands match `level_to_shape()`
in `../responsive.py`. All endpoints are listed on the Connect tab.
