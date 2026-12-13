# Coca-Cola can model: source and license

Files: `textures/coke_basecolor.png`, `textures/coke_metallic.png`, `textures/coke_roughness.png`,
`usd/props/coke_can_geo.usdc` (used by `usd/props/can_slim.usda`).

- Label texture derived from "Soda Cans - Classic 355ml" by mark-peters (Sketchfab), licensed under
  CC BY-NC 4.0 (https://creativecommons.org/licenses/by-nc/4.0/). Non-commercial use only.
- The can shapes (one intact, five dented or crushed) came with the texture in the downloaded Isaac asset
  (`coke_0..5.usda`, 2026-12-10).
- Changes made here (`tools/import_coke_can.py`): body meshes reduced from 172 k to 30 k triangles (meshlab quadric
  edge collapse with texture), x and y scaled by 0.99 to the real 52.5 mm can, textures resized from 4096 to 2048 px,
  red ink of the colour texture darkened (x 0.43, linear) and desaturated (G and B 0.15 x R) to match real camera
  frames.
