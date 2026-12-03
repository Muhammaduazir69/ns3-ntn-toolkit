# Branding assets and credits

This folder holds the "Orbit Night" identity used by the toolkit README and the module READMEs:

| File | What it is |
|---|---|
| `banner-dark.png`, `banner-light.png` | README banner, 1280 x 320, one per color scheme |
| `logo-mark.svg` | Logo mark (orbit ellipse, ground arc, satellite dot, handover spark); adapts to the color scheme |
| `icons/modules/<id>-128.webp` | 128 px raster icon for each toolkit module (and `nr`) |
| `icons/svg/<id>.svg` | Line icons for the modules and for ten network node types |

The banner, the logo mark and the SVG line icons are original drawings. The raster module icons are original
three.js renders (fixed isometric camera, 35.264 deg elevation, 45 deg azimuth, ACES tone mapping). Some of them
use the third-party models and images listed below; everything else in the scenes is original geometry. Each
module README also carries a copy of its own icon as `doc/figures/<id>-icon.webp`, so the README renders the same
way in the standalone module repository.

## Third-party sources

| Source | Author | License | Used in |
|---|---|---|---|
| [Satellite Kit](https://science.nasa.gov/3d-resources/satellite-kit/) (body 2, wings 2, radio 2; [glTF files](https://github.com/nasa/NASA-3D-Resources/tree/master/3D%20Models/Satellite%20Kit)) | NASA 3D Resources (NASA Ames Research Center and contributors) | [NASA Images and Media Usage Guidelines](https://www.nasa.gov/nasa-brand-center/images-and-media/) | ntn-constellation, ntn-cho, ntn-rrc, ntn-traffic, thz-ntn, ntn-sagin; LEO satellite node icon |
| [Tracking and Data Relay Satellite (TDRS) (A)](https://github.com/nasa/NASA-3D-Resources/tree/master/3D%20Models/Tracking%20and%20Data%20Relay%20Satellites%20(TDRS)%20(A)) | NASA 3D Resources (NASA Ames Research Center and contributors) | [NASA Images and Media Usage Guidelines](https://www.nasa.gov/nasa-brand-center/images-and-media/) | GEO satellite node icon |
| [Tall Dish](https://github.com/nasa/NASA-3D-Resources/tree/master/3D%20Models/Tall%20Dish) (dish, post, turntable) | NASA 3D Resources (NASA Ames Research Center and contributors) | [NASA Images and Media Usage Guidelines](https://www.nasa.gov/nasa-brand-center/images-and-media/) | Gateway node icon |
| [Blue Marble: A Seamless Image Mosaic of the Earth (2048 x 1024)](https://svs.gsfc.nasa.gov/2915/) | NASA/Goddard Space Flight Center Scientific Visualization Studio; Blue Marble data courtesy of Reto Stockli (NASA/GSFC) and NASA's Earth Observatory | [NASA Images and Media Usage Guidelines](https://www.nasa.gov/nasa-brand-center/images-and-media/) | ntn-digital-twin (color map of the textured half of the Earth) |
| [Studio Small 09 HDRI (1k)](https://polyhaven.com/a/studio_small_09) | Sergej Majboroda (Poly Haven) | [CC0 1.0](https://creativecommons.org/publicdomain/zero/1.0/) | Image-based lighting of every raster icon; never visible in the renders |

Modifications: the NASA models had their materials replaced by the icon set's shared materials (desaturated base
colors); no textures or insignia were kept. NASA content is not copyrighted; its use here implies no NASA
endorsement, and no NASA insignia is used.
