"""Apparence du robot : copies des STL en GLB, pour l'affichage seulement.

Chaque pièce reçoit des arrondis lisses et des arêtes nettes, une matière (rugosité,
métal) et un ombrage des creux calculé une fois pour toutes. Les copies sont dans
urdf/meshes_rendu et ne sont refaites que si un STL change. Les STL ne changent pas.
"""

import math
import xml.etree.ElementTree as ET
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

import numpy as np
import trimesh
from PIL import Image
from trimesh.visual.material import PBRMaterial
from trimesh.visual.texture import TextureVisuals

# Nom de matière dans les URDF -> (rugosité, métal). Le reste est un plastique imprimé.
MATIERES = {"alu": (0.34, 0.55), "acier": (0.28, 0.75), "noir": (0.45, 0.0), "gris": (0.40, 0.25),
            "caoutchouc": (0.62, 0.0), "servo_boitier": (0.32, 0.10), "circuit": (0.40, 0.0)}
PLASTIQUE = (0.46, 0.0)

VOXEL, PORTEE = 1.2e-3, 0.050  # m : finesse et distance maximale de l'ombrage des creux
FORCE = 0.88


def _directions(n=64):
    i = np.arange(n) + 0.5
    z, a = 1 - 2 * i / n, math.pi * (1 + 5**0.5) * i
    r = np.sqrt(1 - z * z)
    return np.column_stack((r * np.cos(a), r * np.sin(a), z))


def ombrer(points, normales, solides, sol=False):
    """Part de lumière ambiante reçue par chaque point : 1 à découvert, moins dans un creux."""
    mini = min(s.bounds[0].min() for s in solides) - 2 * VOXEL
    taille = int((max(s.bounds[1].max() for s in solides) - mini) / VOXEL) + 3
    grille = np.zeros((taille,) * 3, bool)
    for s in solides:
        surface, _ = trimesh.sample.sample_surface(s, int(s.area / VOXEL**2 * 4) + 100, seed=1)
        grille[tuple(((surface - mini) / VOXEL).astype(int).T)] = True
    if sol:
        grille[:, :, :max(0, int(-mini / VOXEL))] = True
    recu, total = np.zeros(len(points)), np.zeros(len(points))
    distances = np.geomspace(2.6 * VOXEL, PORTEE, 12)
    for d in _directions():
        cosinus = np.clip(normales @ d, 0, None)
        vus = np.flatnonzero(cosinus > 0.05)
        bouche = np.zeros(len(vus))
        for distance in distances:
            p = points[vus] + normales[vus] * 1.6 * VOXEL + d * distance
            i = ((p - mini) / VOXEL).astype(int)
            dedans = np.all((i >= 0) & (i < taille), axis=1)
            touche = np.zeros(len(vus), bool)
            touche[dedans] = grille[tuple(i[dedans].T)]
            bouche = np.maximum(bouche, touche * (1 - 0.8 * distance / PORTEE))
        recu[vus] += cosinus[vus] * (1 - bouche)
        total += cosinus
    return 1 - FORCE * (1 - recu / total)


def _rampe(rgba):
    """Image d'une couleur, du noir (u = 0,1) à sa valeur (u = 0,9), en lumière linéaire."""
    lumiere = np.clip((np.linspace(0, 1, 256) - 0.1) / 0.8, 0, 1)[:, None] * np.array(rgba[:3]) ** 2.2
    return Image.fromarray(np.round(255 * np.tile(lumiere ** (1 / 2.2), (4, 1, 1))).astype(np.uint8))


def _exporter(fichier, sommets, faces, normales, uv, matiere):
    m = trimesh.Trimesh(sommets, faces, vertex_normals=normales, process=False,
                        visual=TextureVisuals(uv=uv, material=matiere))
    fichier.write_bytes(trimesh.exchange.gltf.export_glb(trimesh.Scene(m), include_normals=True))


def _ombre_au_sol(fichier, longueur, largeur):
    """Tache sombre et floue sous le châssis, qui le pose sur le plancher."""
    n, marge = 128, 0.035
    demi = np.array((longueur, largeur)) / 2 + marge
    x, y = np.meshgrid(*(np.linspace(-d, d, n) for d in demi), indexing="ij")
    dehors = np.hypot(np.clip(np.abs(x) - demi[0] + 2 * marge, 0, None), np.clip(np.abs(y) - demi[1] + 2 * marge, 0, None))
    alpha = 0.62 * np.clip(1 - dehors / (2 * marge), 0, 1) ** 1.6
    image = np.zeros((n, n, 4), np.uint8)
    image[..., 3] = np.round(255 * alpha)
    coins = np.array(((-1, -1, 0), (1, -1, 0), (1, 1, 0), (-1, 1, 0))) * (*demi, 0) + (0, 0, 0.0012)
    _exporter(fichier, coins, [(0, 1, 2), (0, 2, 3)], np.tile((0, 0, 1.0), (4, 1)), ((0, 0), (0, 1), (1, 1), (1, 0)),
              PBRMaterial(name="ombre", baseColorTexture=Image.fromarray(image), alphaMode="BLEND",
                          roughnessFactor=1.0, metallicFactor=0.0))


def habiller(robot, dossier):
    """Remplace les visuels STL de l'arbre XML `robot` par leurs copies en GLB."""
    dossier.mkdir(exist_ok=True)
    with ThreadPoolExecutor(4) as fils:
        list(fils.map(lambda lien: _habiller_lien(lien, dossier), robot.iter("link")))


def _habiller_lien(lien, dossier):
    pieces = [(v, v.find("geometry/mesh"), v.find("material")) for v in lien.findall("visual")]
    pieces = [(v, m, c) for v, m, c in pieces if m is not None and c is not None and m.get("filename").endswith(".stl")]
    if not pieces:
        return
    sources = [dossier.parent / m.get("filename") for _, m, _ in pieces]
    copies = [dossier / f"{lien.get('name')}_{s.stem}.glb" for s in sources]
    chassis = lien.get("name") == "chassis"
    recent = max(f.stat().st_mtime for f in (*sources, Path(__file__)))
    if not all(c.exists() and c.stat().st_mtime > recent for c in copies):
        solides = [trimesh.load(s, force="mesh") for s in sources]
        if chassis:
            cadre = np.ptp(np.vstack([s.bounds for s in solides]), axis=0)
            _ombre_au_sol(dossier / "chassis_ombre.glb", cadre[0], cadre[1])
        for solide, (_, _, couleur), copie in zip(solides, pieces, copies):
            s, f = trimesh.remesh.subdivide_to_size(solide.vertices, solide.faces, 0.008, max_iter=12)
            fin = trimesh.Trimesh(s, f)
            fin.update_faces(fin.nondegenerate_faces())
            fin = trimesh.graph.smooth_shade(fin, angle=math.radians(32))
            clarte = ombrer(fin.vertices, fin.vertex_normals, solides, sol=chassis)
            rugosite, metal = MATIERES.get(couleur.get("name"), PLASTIQUE)
            rgba = [float(v) for v in couleur.find("color").get("rgba").split()]
            _exporter(copie, fin.vertices, fin.faces, fin.vertex_normals,
                      np.column_stack((0.1 + 0.8 * clarte, np.full(len(clarte), 0.5))),
                      PBRMaterial(name=couleur.get("name"), baseColorTexture=_rampe(rgba),
                                  roughnessFactor=rugosite, metallicFactor=metal))
    for (visuel, maillage, couleur), copie in zip(pieces, copies):
        maillage.set("filename", f"{dossier.name}/{copie.name}")
        visuel.remove(couleur)
    if chassis:
        visuel = ET.SubElement(lien, "visual")
        ET.SubElement(ET.SubElement(visuel, "geometry"), "mesh", filename=f"{dossier.name}/chassis_ombre.glb")
