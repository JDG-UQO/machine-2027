"""Génère le terrain du Défi Machine 2027 : terrain.urdf et meshes_terrain/*.glb.

Les cotes viennent du cahier de construction (numéros de page dans les commentaires), la
disposition vient de ../terrain.toml. simuler.py relance ce script quand l'un des deux a
changé ; à la main :  python urdf/generer_terrain.py

Tout est en pouces ici, en mètres dans les fichiers produits. Repère : celui du robot, x
vers le fond du terrain, y vers la GAUCHE, z = 0 sur le plancher. Le y de terrain.toml
(vers la droite) devient donc -y.
"""

import math
import tomllib
from pathlib import Path

import numpy as np
import trimesh
from PIL import Image, ImageDraw
from scipy import ndimage
from trimesh.visual.material import PBRMaterial
from trimesh.visual.texture import TextureVisuals

ICI = Path(__file__).parent
DISPOSITION = ICI.parent / "terrain.toml"
MAILLAGES = ICI / "meshes_terrain"
PO = 0.0254

# Terrain (p. 80 et 81) : panneau perforé de 1/4 po sur des 2x6, parois de 1/4 x 11 po.
LONG, LARGE, RIVIERE = 96.0, 48.0, 12.0
PAROI, SOL, MURET = 0.25, -5.75, 5.25
DEPART = 12.0  # rayon du quart de cercle
ZONE_LONG, ZONE_LARGE, ZONE_BAS, ZONE_HAUT = 24.0, 5.75, 3.75, 9.25
# Bacs d'expédition (cahier du défi, 2.4.3) : posés au sol, bord au ras du plancher.
BAC_X, BAC_Y, BAC_Z, BAC_ECART = 7.6, 8.7, 6.0, 1.5
# Dans l'ordre de la figure 2, de gauche à droite vu des bacs.
BACS = [("bac_rouge", "bac_orange", "bac_jaune"), ("bac_vert", "bac_bleu", "bac_violet")]
ROULEAU_D, ROULEAU_L = 3.25, 2.375

HASARD = np.random.default_rng(2027)


# ------------------------------------------------------------------ textures

def bruit(taille, periodes, graine):
    """Bruit lissé et raccordable, de moyenne 0 et d'écart-type 1. `periodes` en (y, x)."""
    # Un bruit lent se calcule sur une petite grille, agrandie ensuite : bien plus rapide.
    pas = [max(1, int(t / p / 4)) for t, p in zip(taille, periodes)]
    petite = [math.ceil(t / k) for t, k in zip(taille, pas)]
    g = np.random.default_rng(graine).standard_normal(petite).astype(np.float32)
    g = ndimage.gaussian_filter(g, [t / p / 2 / k for t, p, k in zip(taille, periodes, pas)], mode="wrap")
    for axe, (n, m) in enumerate(zip(taille, petite)):
        if n != m:
            position = np.arange(n) * m / n
            bas = position.astype(int)
            part = (position - bas).astype(np.float32).reshape([-1 if a == axe else 1 for a in (0, 1)])
            g = np.take(g, bas, axe) * (1 - part) + np.take(g, (bas + 1) % m, axe) * part
    return (g - g.mean()) / g.std()


def image(rgb):
    return Image.fromarray(np.clip(rgb, 0, 255).astype(np.uint8))


def bois(couleur, contraste, graine, cernes=9.0):
    """Placage de bois raccordable, fil selon u. L'image couvre 24 po."""
    n = 1024
    v = np.arange(n)[:, None] / n
    ondule = 0.030 * bruit((n, n), (3, 2), graine) + 0.008 * bruit((n, n), (12, 3), graine + 1)
    cerne = np.sin(2 * np.pi * (cernes * v + cernes * ondule * 2.2))
    fibre = bruit((n, n), (420, 10), graine + 2)
    tache = bruit((n, n), (4, 3), graine + 3)
    ton = contraste * (0.55 * cerne + 0.45 * fibre + 0.6 * tache)
    return image(np.array(couleur) + ton[..., None] * np.array((1.0, 1.08, 1.15)))


def tranche():
    """Chant de contreplaqué : cinq plis, un par bande de la hauteur."""
    n = 256
    plis = np.repeat((205, 168, 208, 165, 203), n // 5 + 1)[:n]
    ton = plis[:, None] + 7 * bruit((n, n), (60, 14), 40)
    return image(ton[..., None] * np.array((1.0, 0.83, 0.62)))


def ombre_contact(masque, px_par_po, portee, force):
    """Assombrissement autour des objets posés : 1 loin d'eux, 1 - force à leur pied."""
    return 1 - force * np.exp(-ndimage.distance_transform_edt(~masque) / px_par_po / portee)


def empreintes(taille, px_par_po, x0, y0, boites):
    """Masque (lignes = x, colonnes = y) des boîtes vues de dessus."""
    dessin = Image.new("1", (taille[1], taille[0]))
    crayon = ImageDraw.Draw(dessin)
    for coins in boites:
        crayon.polygon([((y - y0) * px_par_po, (x - x0) * px_par_po) for x, y in coins], fill=1)
    return np.array(dessin)


def plancher(section, boites):
    """Panneau perforé (trous de 1/4 po tous les pouces), départ peint, ombres de contact."""
    d = 32  # pixels par pouce
    nx, ny = int(LONG * d), int(LARGE * d)
    y_max = -section * (LARGE + RIVIERE)
    y0 = y_max - LARGE
    fibre = 3.2 * bruit((nx, ny), (500, 260), 10 + section) + 3.0 * bruit((nx, ny), (9, 5), 20 + section)
    rgb = np.array((184.0, 150.0, 110.0)) + fibre[..., None]

    x, y = (np.arange(nx) + 0.5) / d, y0 + (np.arange(ny) + 0.5) / d
    coin = y_max if section == 0 else y0
    rayon = np.hypot(x[:, None], y[None, :] - coin)
    dedans = np.clip((DEPART - rayon) * d, 0, 1)[..., None]
    rgb = rgb * (1 - 0.80 * dedans) + np.array((158, 200, 52)) * 0.80 * dedans
    liseret = np.clip(1.5 - np.abs(rayon - DEPART + 0.25) * d / 6, 0, 1)[..., None]
    rgb = rgb * (1 - 0.9 * liseret) + np.array((246, 246, 240)) * 0.9 * liseret

    trou = np.hypot((x[:, None] % 1) - 0.5, (y[None, :] % 1) - 0.5)
    creux = np.clip((0.125 - trou) * d + 0.5, 0, 1)[..., None]
    bord = np.exp(-(((trou - 0.145) * d) ** 2) / 1.5)[..., None]
    rgb = rgb * (1 - 0.10 * bord)
    rgb = rgb * (1 - creux) + np.array((52, 37, 25)) * creux
    joint = np.exp(-(((x - LONG / 2) * d / 1.6) ** 2))[:, None, None]  # deux demi-feuilles
    rgb *= 1 - 0.6 * joint

    reduit = 4
    masque = empreintes((nx // reduit, ny // reduit), d / reduit, 0, y0, boites)
    masque = np.pad(masque, 1, constant_values=True)  # parois tout autour
    if section == 0:  # ni paroi ni ombre du côté de la rivière
        masque[:, 0] = False
    else:
        masque[:, -1] = False
    ombre = ombre_contact(masque, d / reduit, 1.1, 0.42)[1:-1, 1:-1]
    rgb *= np.kron(ndimage.gaussian_filter(ombre, 1.0), np.ones((reduit, reduit)))[..., None]
    return image(rgb)


def riviere():
    n = 1024
    vague = bruit((n * 2, n // 4), (40, 5), 60) + 0.6 * bruit((n * 2, n // 4), (110, 14), 61)
    crete = 0.6 * np.exp(-(vague / 0.35) ** 2)
    rgb = np.array((36.0, 128.0, 158.0)) + (7 * vague)[..., None] + crete[..., None] * np.array((26, 34, 34))
    return image(rgb)


def scene_sol(boites):
    """Sol de la salle, sombre et mat, qui s'éteint vers les bords. Couvre 12 x 12 m."""
    n, cote = 2048, SALLE / PO
    d = n / cote
    x = (np.arange(n) + 0.5) / d - cote / 2
    grain = 1.1 * bruit((n, n), (700, 700), 70) + 1.6 * bruit((n, n), (14, 14), 71)
    rayon = np.hypot(x[:, None], x[None, :]) / (cote / 2)
    eteint = np.clip((rayon - 0.30) / 0.62, 0, 1) ** 1.2
    masque = empreintes((n, n), d, CENTRE[0] - cote / 2, CENTRE[1] - cote / 2, boites)
    ton = (58 + grain) * ombre_contact(masque, d, 7.0, 0.55)
    ton = ton * (1 - eteint) + 13 * eteint
    return image(ton[..., None] * np.array((0.93, 1.0, 1.10)))


def carton(metal):
    """Ballot : tranches de carton ondulé empilées, et deux feuillards. Image d'une face."""
    n = 256
    alea = np.random.default_rng(80 + metal)
    lignes = np.empty(0)
    while len(lignes) < n:
        e = alea.integers(8, 14)
        profil = np.ones(e) * alea.uniform(0.86, 1.06)
        profil[:2] *= 0.62
        lignes = np.append(lignes, profil)
    onde = 1 + 0.10 * np.sin(np.arange(n) * 2 * np.pi / 7)[None, :]
    ton = lignes[:n, None] * onde * (1 + 0.03 * bruit((n, n), (40, 40), 82))
    rgb = ton[..., None] * np.array((196.0, 150.0, 98.0))
    for c in (0.27, 0.73):
        a, b = int((c - 0.035) * n), int((c + 0.035) * n)
        rgb[:, a:b] = (150, 156, 164) if metal else (232, 226, 210)
        rgb[:, (a - 1, b)] *= 0.55
    return image(rgb)


SALLE = 12.0  # m
CENTRE = (LONG / 2, -(LARGE + RIVIERE / 2))

MATIERES = {}  # nom -> (image ou couleur sRGB, rugosité, métal)


def matieres():
    MATIERES.update({
        "contreplaque": (bois((206, 172, 128), 9, 1), 0.62, 0.0),
        "mdf": (bois((186, 146, 102), 5, 5, cernes=3), 0.70, 0.0),
        "pin": (bois((204, 172, 126), 9, 8, cernes=11), 0.66, 0.0),
        "chant": (tranche(), 0.75, 0.0),
        "riviere": (riviere(), 0.25, 0.0),
        "bleu": ((24, 70, 168), 0.42, 0.0),
        "bleu_fonce": ((14, 40, 104), 0.50, 0.0),
        "violet": ((122, 32, 142), 0.42, 0.0),
        "vert": ((52, 128, 44), 0.50, 0.0),
        "jaune": ((214, 158, 30), 0.45, 0.0),
        "rouge": ((206, 36, 28), 0.35, 0.0),
        "gris": ((92, 98, 106), 0.48, 0.0),
        "gris_fonce": ((56, 60, 66), 0.50, 0.0),
        "noir": ((26, 27, 30), 0.38, 0.0),
        "fond_noir": ((12, 12, 13), 0.9, 0.0),
        "papier": ((238, 236, 230), 0.85, 0.0),
        "encre_rouge": ((208, 40, 40), 0.4, 0.0),
        "encre_verte": ((44, 160, 72), 0.4, 0.0),
        "encre_bleue": ((40, 84, 200), 0.4, 0.0),
        "bac_rouge": ((206, 62, 34), 0.40, 0.0),
        "bac_orange": ((226, 128, 34), 0.40, 0.0),
        "bac_jaune": ((226, 204, 40), 0.40, 0.0),
        "bac_vert": ((70, 176, 50), 0.40, 0.0),
        "bac_bleu": ((34, 140, 200), 0.40, 0.0),
        "bac_violet": ((138, 44, 186), 0.40, 0.0),
    })


# ------------------------------------------------------------------ géométrie

def extruder(contour, y0, y1):
    """Contour fermé (x, z), même concave, extrudé de y0 à y1."""
    p = np.asarray(contour, float)
    aire = lambda a, b, c: (b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0])
    if sum(aire((0, 0), a, b) for a, b in zip(p, np.roll(p, -1, axis=0))) < 0:
        p = p[::-1]
    reste, triangles = list(range(len(p))), []
    while len(reste) > 2:  # on coupe les oreilles une à une
        for k in range(len(reste)):
            i, j, l = reste[k - 1], reste[k], reste[(k + 1) % len(reste)]
            autres = (q for q in reste if q not in (i, j, l))
            if aire(p[i], p[j], p[l]) > 1e-9 and not any(
                    min(aire(p[i], p[j], p[q]), aire(p[j], p[l], p[q]), aire(p[l], p[i], p[q])) >= 0 for q in autres):
                triangles.append((i, j, l))
                break
        reste.remove(j)
    n, t = len(p), np.array(triangles)
    sommets = np.vstack([np.column_stack((p[:, 0], np.full(n, y), p[:, 1])) for y in (y0, y1)])
    i, j = np.arange(n), np.roll(np.arange(n), -1)
    cotes = np.vstack((np.column_stack((i, j + n, j)), np.column_stack((i, i + n, j + n))))
    return trimesh.Trimesh(sommets, np.vstack((t, t[:, ::-1] + n, cotes)), process=False)


class Dessin:
    """Accumule les faces par matière et les boîtes de collision, en pouces."""

    def __init__(self):
        self.faces, self.collisions, self.pose = {}, [], np.eye(4)

    def placer(self, x, y, angle=0.0, z=0.0):
        """Repère local des pièces suivantes : la façade regarde vers les -x locaux."""
        self.pose = trimesh.transformations.rotation_matrix(math.radians(angle), (0, 0, 1))
        self.pose[:3, 3] = (x, y, z)

    def maillage(self, matiere, sommets, triangles, normales, uv):
        sommets = trimesh.transform_points(sommets, self.pose)
        normales = np.asarray(normales) @ self.pose[:3, :3].T
        self.faces.setdefault(matiere, []).append((sommets, np.asarray(triangles), normales, np.asarray(uv)))

    def plaque(self, matiere, coins, uv=None):
        """Quadrilatère plan, coins dans le sens direct vu de l'extérieur."""
        coins = np.asarray(coins, float)
        u, v = coins[1] - coins[0], coins[3] - coins[0]
        n = np.cross(coins[1] - coins[0], coins[2] - coins[0])
        n /= np.linalg.norm(n)
        if uv is None:
            lu, lv = np.linalg.norm(u), np.linalg.norm(v)
            if matiere in ("contreplaque", "mdf", "pin"):
                if min(lu, lv) <= 0.3 and matiere != "pin":  # chant : les plis suivent l'épaisseur
                    matiere = "chant"
                    uv = np.array([(0, 0), (lu / 8, 0), (lu / 8, 1), (0, 1)])
                    if lv > lu:
                        uv = np.array([(0, 0), (0, 1), (lv / 8, 1), (lv / 8, 0)])
                else:  # le fil du bois suit le grand côté
                    uv = np.array([(0, 0), (lu, 0), (lu, lv), (0, lv)]) / 24
                    if lv > lu:
                        uv = uv[:, ::-1]
                uv = uv + (HASARD.random(2) if matiere != "chant" else (HASARD.random(), 0))
            else:
                uv = np.zeros((4, 2))
        self.maillage(matiere, coins, [(0, 1, 2), (0, 2, 3)], np.tile(n, (4, 1)), uv)

    def boite(self, matiere, mini, maxi, solide=True, sauf=""):
        """Boîte alignée sur le repère local. `sauf` : faces invisibles, ex. "z-"."""
        (x0, y0, z0), (x1, y1, z1) = mini, maxi
        faces = {
            "x-": ((x0, y1, z0), (x0, y0, z0), (x0, y0, z1), (x0, y1, z1)),
            "x+": ((x1, y0, z0), (x1, y1, z0), (x1, y1, z1), (x1, y0, z1)),
            "y-": ((x0, y0, z0), (x1, y0, z0), (x1, y0, z1), (x0, y0, z1)),
            "y+": ((x1, y1, z0), (x0, y1, z0), (x0, y1, z1), (x1, y1, z1)),
            "z-": ((x0, y1, z0), (x1, y1, z0), (x1, y0, z0), (x0, y0, z0)),
            "z+": ((x0, y0, z1), (x1, y0, z1), (x1, y1, z1), (x0, y1, z1)),
        }
        for nom, coins in faces.items():
            if nom not in sauf.split():
                self.plaque(matiere, coins)
        if solide:
            self.solide(mini, maxi)

    def solide(self, mini, maxi):
        mini, maxi = np.array(mini, float), np.array(maxi, float)
        pose = self.pose @ trimesh.transformations.translation_matrix((mini + maxi) / 2)
        self.collisions.append((pose, maxi - mini))

    def profil(self, matiere, points, y0, y1):
        """Plaque découpée : contour (x, z) extrudé de y0 à y1. Visuel seulement."""
        solide = extruder(points, y0, y1)
        for face, normale in zip(solide.triangles, solide.face_normals):
            nom, plan = matiere, face[:, (0, 2)]
            if abs(normale[1]) < 0.5 and matiere in ("contreplaque", "mdf"):
                nom, plan = "chant", np.column_stack((face[:, 0] + face[:, 2], (face[:, 1] - y0) / (y1 - y0) * 24))
            self.maillage(nom, face, [(0, 1, 2)], np.tile(normale, (3, 1)), plan / 24 + 0.13)

    def solide_rond(self, matiere, maillage):
        """Maillage courbe : normales adoucies sauf aux arêtes vives."""
        maillage.merge_vertices()
        lisse = trimesh.graph.smooth_shade(maillage, angle=math.radians(40))
        self.maillage(matiere, lisse.vertices, lisse.faces, lisse.vertex_normals, np.zeros((len(lisse.vertices), 2)))

    def cylindre(self, matiere, centre, rayon, longueur, axe=(0, 0, 1), rayon_int=0.0, cotes=40):
        if rayon_int:
            m = trimesh.creation.annulus(rayon_int, rayon, longueur, sections=cotes)
        else:
            m = trimesh.creation.cylinder(rayon, longueur, sections=cotes)
        m.apply_transform(trimesh.geometry.align_vectors((0, 0, 1), axe))
        m.apply_translation(centre)
        self.solide_rond(matiere, m)

    def entonnoir(self, matiere, haut, bas, z_haut, z_bas):
        """Quatre pans inclinés entre deux rectangles (x0, y0, x1, y1)."""
        coins = lambda r, z: [(r[0], r[1], z), (r[2], r[1], z), (r[2], r[3], z), (r[0], r[3], z)]
        h, b = coins(haut, z_haut), coins(bas, z_bas)
        for i in range(4):
            j = (i + 1) % 4
            self.plaque(matiere, (h[i], h[j], b[j], b[i]))

    def scene(self, noms=None):
        scene = trimesh.Scene()
        for nom, morceaux in self.faces.items():
            decalage, s, t, n, uv = 0, [], [], [], []
            for sommets, triangles, normales, coord in morceaux:
                s.append(sommets), t.append(triangles + decalage), n.append(normales), uv.append(coord)
                decalage += len(sommets)
            aspect, rugosite, metal = MATIERES[nom]
            image_ou_couleur = ({"baseColorTexture": aspect} if isinstance(aspect, Image.Image)
                                else {"baseColorFactor": (*aspect, 255)})
            matiere = PBRMaterial(name=nom, roughnessFactor=rugosite, metallicFactor=metal, **image_ou_couleur)
            m = trimesh.Trimesh(np.vstack(s) * PO, np.vstack(t), vertex_normals=np.vstack(n), process=False,
                                visual=TextureVisuals(uv=np.vstack(uv), material=matiere))
            scene.add_geometry(m, node_name=nom, geom_name=nom)
        return scene

    def exporter(self, fichier):
        fichier.write_bytes(trimesh.exchange.gltf.export_glb(self.scene(), include_normals=True))


# ------------------------------------------------------------------ terrain

def section(d, numero, surface_zone):
    """Une moitié du terrain. `m` renverse la section 2, symétrique de la section 1."""
    m = 1 if numero == 0 else -1
    bord = 0.0 if numero == 0 else -(2 * LARGE + RIVIERE)
    d.placer(0, 0)

    def boite(matiere, x0, x1, t0, t1, z0, z1, **options):
        """t : distance vers l'intérieur depuis le bord extérieur de la section."""
        ya, yb = sorted((bord - m * t0, bord - m * t1))
        d.boite(matiere, (x0, ya, z0), (x1, yb, z1), **options)

    # Plancher perforé : l'image est faite pour cette section, x en lignes et y en colonnes.
    ya, yb = sorted((bord, bord - m * LARGE))
    d.plaque(f"plancher_{numero + 1}", ((0, ya, 0), (LONG, ya, 0), (LONG, yb, 0), (0, yb, 0)),
             uv=((0, 1), (0, 0), (1, 0), (1, 1)))
    d.solide((0, ya, SOL), (LONG, yb, 0))
    # Madriers visibles du côté de la rivière et sous l'ouverture des bacs.
    boite("mdf", 0, LONG, LARGE, LARGE - 0.02, -PAROI, 0, solide=False, sauf="z+ z- x- x+")
    boite("pin", 0, LONG, LARGE, LARGE - 1.5, SOL, -PAROI, solide=False, sauf="z+ z- x- x+")
    boite("pin", 0, 1.5, 0, LARGE, SOL, -0.02, solide=False, sauf="z+ z- x+")

    # Parois : grand côté, fond, puis façade ouverte devant les bacs.
    boite("contreplaque", -PAROI, LONG + PAROI, -PAROI, 0, SOL, MURET)
    boite("contreplaque", LONG, LONG + PAROI, 0, LARGE, SOL, MURET)
    plein = LARGE - 3 * (BAC_Y + BAC_ECART)
    boite("contreplaque", -PAROI, 0, 0, plein, SOL, MURET)
    couleurs = BACS[numero] if numero == 0 else BACS[numero][::-1]
    for i, couleur in enumerate(couleurs):
        t = plein + i * (BAC_Y + BAC_ECART)
        boite("contreplaque", -PAROI, 0, t + BAC_Y, t + BAC_Y + BAC_ECART, SOL, MURET)
        # Bac : fond, quatre parois et un rebord.
        x1, e = -PAROI - 0.05, 0.12
        x0, haut = x1 - BAC_X, SOL + BAC_Z
        boite(couleur, x0, x1, t, t + BAC_Y, SOL + 0.05, SOL + 0.05 + e)
        boite(couleur, x0, x0 + e, t, t + BAC_Y, SOL + 0.05, haut)
        boite(couleur, x1 - e, x1, t, t + BAC_Y, SOL + 0.05, haut)
        boite(couleur, x0, x1, t, t + e, SOL + 0.05, haut)
        boite(couleur, x0, x1, t + BAC_Y - e, t + BAC_Y, SOL + 0.05, haut)
        r = 0.22
        boite(couleur, x0 - r, x0 + e, t - r, t + BAC_Y + r, haut - 0.3, haut + 0.02, solide=False)
        boite(couleur, x0, x1 - e, t - r, t + e, haut - 0.3, haut + 0.02, solide=False)
        boite(couleur, x0, x1 - e, t + BAC_Y - e, t + BAC_Y + r, haut - 0.3, haut + 0.02, solide=False)

    # Zone de ressources : un 2x6 à plat contre la paroi, entouré de planches (p. 80 et 81).
    t0 = -PAROI - ZONE_LARGE
    boite("pin", PAROI, ZONE_LONG - PAROI, t0 + PAROI, -PAROI, surface_zone - 1.5, surface_zone)
    boite("contreplaque", 0, ZONE_LONG, t0, t0 + PAROI, ZONE_BAS, ZONE_HAUT)
    boite("contreplaque", 0, PAROI, t0 + PAROI, -PAROI, ZONE_BAS, ZONE_HAUT)
    boite("contreplaque", ZONE_LONG - PAROI, ZONE_LONG, t0 + PAROI, -PAROI, ZONE_BAS, ZONE_HAUT)


def machine_a_papier(d, x, y):
    """Distributeur de rouleaux (p. 7 à 10) et recycleur à carton (p. 12 et 13).

    x local : le long de la machine, 0 au bout « ballots », vers la section 2.
    """
    d.placer(x, -y, -90)
    e, demi = PAROI, 2.25
    contour = ((0, 0), (21.5, 0), (21.5, 2.25), (18, 2.25), (18, 12), (0, 12))
    for y0 in (-demi, demi - e):
        d.profil("contreplaque", contour, y0, y0 + e)
        d.solide((0, y0, 0), (18, y0 + e, 12))
        d.solide((18, y0, 0), (21.5, y0 + e, 2.25))
    d.boite("contreplaque", (0, -demi + e, 0), (e, demi - e, 12))
    d.boite("contreplaque", (e, -demi + e, 12 - e), (12, demi - e, 12))
    d.boite("contreplaque", (18 - e, -demi + e, 6), (18, demi - e, 12))
    d.boite("contreplaque", (21.5 - e, -demi + e, 0), (21.5, demi - e, 3.25))
    d.boite("contreplaque", (18, -demi + e, 2.25 - e), (21.5 - e, demi - e, 2.25))
    d.boite("rouge", (18, -0.45, 7.05), (18.35, 0.45, 7.95))
    d.boite("noir", (18, -0.6, 6.9), (18.12, 0.6, 8.1), solide=False)
    # Rampes et rouleaux en réserve.
    rampe = lambda x0, z0, x1, z1: d.profil(
        "contreplaque", ((x0, z0), (x1, z1), (x1, z1 + e), (x0, z0 + e)), -demi + e, demi - e)
    rampe(e, 4.3, 18, 2.0)
    rampe(3.5, 7.5, 18 - e, 8.7)
    for i in range(5):
        z = 4.3 + e + ROULEAU_D / 2 - 0.13 * (2.0 + 3.3 * i)
        rouleau(d, (2.0 + 3.3 * i, 0, z + 0.1))
    for i in range(4):
        rouleau(d, (5.2 + 3.3 * i, 0, 7.75 + 0.083 * (1.7 + 3.3 * i) + ROULEAU_D / 2 + 0.05))
    d.cylindre("bleu", (16.6, 0, 2.9), 1.5, 0.9, axe=(0, 1, 0))

    # Recycleur : ouverture du côté de la section 1, posé contre le distributeur.
    d.placer(x + demi + 3.5, -y, -90)
    contour = ((0, 0), (8, 0), (8, 9), (0.75, 9), (4.25, 6.38), (4.25, 2.5), (0, 2.5))
    for y0 in (-3.5, 3.5 - e):
        d.profil("contreplaque", contour, y0, y0 + e)
        d.solide((4.25, y0, 2.5), (8, y0 + e, 9))
        d.solide((2.5, y0, 7.6), (4.25, y0 + e, 9))
    d.boite("contreplaque", (0, -3.5, 9), (8, 3.5, 9.25))
    d.boite("contreplaque", (0, -3.25, 0), (e, 3.25, 2.5), solide=False)
    d.boite("contreplaque", (8 - e, -3.25, 0), (8, 3.25, 9), solide=False)
    d.solide((0, -3.5, 0), (8, 3.5, 2.5))
    d.solide((4.3, -3.25, 2.5), (8, 3.25, 9))
    # Deux goulottes bleues imprimées, une par ballot.
    d.boite("bleu", (0.05, -3.25, 2.5), (4.25, 3.25, 2.62), solide=False)
    d.boite("bleu", (4.2, -3.25, 2.5), (4.3, 3.25, 9), solide=False)
    for y0 in (-3.25, -0.125, 3.0):
        d.profil("bleu", ((0.1, 2.5), (4.25, 2.5), (4.25, 9), (0.9, 9), (0.9, 6.2), (0.1, 4.4)), y0, y0 + 0.25)
    d.solide((0.1, -0.125, 2.5), (4.25, 0.125, 4.4))
    for y0 in (-1.6, 1.6):
        d.boite("fond_noir", (4.18, y0 - 0.13, 5.2), (4.2, y0 + 0.13, 7.8), solide=False)


def rouleau(d, centre, axe=(0, 1, 0)):
    d.cylindre("papier", centre, ROULEAU_D / 2, ROULEAU_L, axe=axe, rayon_int=0.5, cotes=32)


def four(d, x, y, angle):
    """Four de 8 x 8 x 8 po (p. 21 à 26) : deux fentes sur le dessus, sortie en façade."""
    d.placer(x, -y, angle)
    d.boite("contreplaque", (-4, -4, 0), (4, 4, PAROI))
    a = 0.79  # profilé d'aluminium 2020
    for sx in (-1, 1):
        for sy in (-1, 1):
            coins = np.sort(np.array(((sx * 4, sy * 4), (sx * (4 - a), sy * (4 - a)))), axis=0)
            d.boite("noir", (*coins[0], PAROI), (*coins[1], 7.75))
    p, r = 4 - a, 0.12
    d.boite("contreplaque", (p + 0.3, -p, PAROI), (p + 0.3 + r, p, 7.75))
    d.boite("contreplaque", (-p, p + 0.3, PAROI), (p, p + 0.3 + r, 7.75))
    d.boite("contreplaque", (-p, -p - 0.3 - r, PAROI), (p, -p - 0.3, 7.75))
    # Façade : porte de 3 x 6 po décalée.
    f0, f1 = -p - 0.3 - r, -p - 0.3
    d.boite("contreplaque", (f0, -p, PAROI), (f1, -2.45, 7.63))
    d.boite("contreplaque", (f0, 0.55, PAROI), (f1, p, 7.63))
    d.boite("contreplaque", (f0, -2.45, 6.25), (f1, 0.55, 7.63))
    d.boite("bleu_fonce", (f1 + 0.05, -2.45, PAROI), (f1 + 0.15, 0.55, 2.4))
    d.profil("bleu", ((f1 + 0.1, 2.3), (1.2, 3.6), (1.2, 3.75), (f1 + 0.1, 2.45)), -2.4, 0.5)
    d.profil("bleu", ((f1 + 0.1, 4.7), (1.2, 5.6), (1.2, 5.75), (f1 + 0.1, 4.85)), -2.4, 0.5)
    for y0 in (-2.5, 0.5):
        d.boite("bleu", (f1 + 0.02, y0, PAROI), (1.2, y0 + 0.08, 6.25), solide=False)
    d.boite("fond_noir", (1.2, -2.5, PAROI), (1.25, 0.6, 6.25), solide=False)
    d.cylindre("rouge", (f1 + 0.7, -0.4, 3.2), 0.45, 0.5, axe=(1, 0, 0))
    # Plafond bleu : poche à gauche, ballot à droite, au fond de l'entonnoir la fente réelle.
    trous = (((0.3, 0.05, 3.3, 3.10), 1.25, 3.25), ((0.3, -3.35, 3.3, -0.30), 2.5, 2.5))
    z0, z1 = 7.75, 8.0
    d.boite("bleu", (-4, -4, z0), (0.3, 4, z1))
    d.boite("bleu", (3.3, -4, z0), (4, 4, z1))
    d.boite("bleu", (0.3, -4, z0), (3.3, -3.35, z1))
    d.boite("bleu", (0.3, -0.30, z0), (3.3, 0.05, z1))
    d.boite("bleu", (0.3, 3.10, z0), (3.3, 4, z1))
    for (x0, y0, x1, y1), dx, dy in trous:
        cx, cy = (x0 + x1) / 2, (y0 + y1) / 2
        dx, dy = min(dx, x1 - x0 - 0.1), min(dy, y1 - y0 - 0.1)
        fente = (cx - dx / 2, cy - dy / 2, cx + dx / 2, cy + dy / 2)
        d.entonnoir("bleu", (x0, y0, x1, y1), fente, z1 - 0.02, 6.9)
        d.entonnoir("bleu_fonce", fente, fente, 6.9, 4.6)
        d.plaque("fond_noir", ((fente[0], fente[1], 4.6), (fente[2], fente[1], 4.6),
                               (fente[2], fente[3], 4.6), (fente[0], fente[3], 4.6)))
        d.solide((x0, y0, 4.2), (x1, y1, 4.6))
        for mini, maxi in (((x0, y0), (fente[0], y1)), ((fente[2], y0), (x1, y1)),
                           ((x0, y0), (x1, fente[1])), ((x0, fente[3]), (x1, y1))):
            if min(maxi[0] - mini[0], maxi[1] - mini[1]) > 0.1:
                d.solide((*mini, 4.6), (*maxi, 7.0))
    for sx in (-1, 1):
        for sy in (-1, 1):
            d.cylindre("noir", (sx * 3.6, sy * 3.6, 8.02), 0.2, 0.08, cotes=16)


def quart_de_rond(d, x0, x1, y0, y1, z0, rayon):
    """Capot violet des récepteurs de cartouches, avec sa fente."""
    arc = [(x1 - rayon * math.cos(t), z0 + rayon * math.sin(t)) for t in np.linspace(0, math.pi / 2, 14)]
    contour = [(x1, z0), *arc]
    d.solide_rond("violet", extruder(contour, y0, y1))
    # Fente de 1/4 po, dans le haut du capot.
    t = math.radians(52)
    fx, fz = x1 - (rayon + 0.01) * math.cos(t), z0 + (rayon + 0.01) * math.sin(t)
    u = np.array((math.sin(t), math.cos(t))) * 0.2
    cy, l = (y0 + y1) / 2, 0.75
    d.plaque("fond_noir", ((fx - u[0], cy + l, fz - u[1]), (fx - u[0], cy - l, fz - u[1]),
                           (fx + u[0], cy - l, fz + u[1]), (fx + u[0], cy + l, fz + u[1])))
    d.solide((x1 - rayon * 0.92, y0, z0), (x1, y1, z0 + rayon * 0.55))
    d.solide((x1 - rayon * 0.6, y0, z0), (x1, y1, z0 + rayon * 0.92))


def melangeur(d, x, y, angle):
    """Carrousel de 23,5 x 7 x 6,1 po (p. 33 à 47) et collecteurs (p. 48 à 51)."""
    d.placer(x, -y, angle)
    e, avant, dos, l = PAROI, -3.5, 3.5, 11.75
    centres = (-7.4, 0.0, 7.4)
    # Socle bas, percé de trois encoches de 2,75 po où tombent les produits.
    limites = [-l, *(v for c in centres for v in (c - 1.375, c + 1.375)), l]
    for y0, y1 in zip(limites[::2], limites[1::2]):
        d.boite("contreplaque", (avant, y0, 0), (avant + 2.7, y1, 2.25))
    d.boite("contreplaque", (avant + 2.7, -l, 0), (dos, l, 2.25), sauf="z-")
    # Dos, joues, séparations et dessus avec sa moulure.
    d.boite("contreplaque", (dos - e, -l, 2.25), (dos, l, 6.1))
    for y0 in (-l, -3.7 - e / 2, 3.7 - e / 2, l - e):
        d.boite("contreplaque", (dos - 4.3, y0, 2.25), (dos - e, y0 + e, 6.1))
    d.boite("contreplaque", (dos - 4.3, -l, 6.1), (dos, l, 6.35))
    d.boite("contreplaque", (dos - 4.3 - e, -l, 5.1), (dos - 4.3, l, 6.35))
    for c, encre in zip(centres, ("encre_rouge", "encre_bleue", "encre_verte")):
        cx, z = avant + 3.35, 2.4
        d.cylindre("violet", (cx, c, z + 1.16), 3.225, 2.32, rayon_int=3.08, cotes=56)
        d.cylindre("violet", (cx, c, z + 0.04), 3.1, 0.08, cotes=56)
        d.cylindre("bleu", (cx, c, z + 1.3), 0.5, 2.6, cotes=24)
        for k in range(5):
            t = 2 * math.pi * (k + 0.5) / 5
            pale = trimesh.creation.box((2.7, 0.08, 2.2))
            pale.apply_translation((1.75, 0, 0))
            pale.apply_transform(trimesh.transformations.rotation_matrix(t, (0, 0, 1)))
            pale.apply_translation((cx, c, z + 1.16))
            d.solide_rond("violet", pale)
        # Les produits en attente dans la roue : cône, boule, demi-cylindre.
        px = cx - 1.9
        if encre == "encre_rouge":
            forme = trimesh.creation.cone(1.0, 2.0, sections=32)
            forme.apply_transform(trimesh.geometry.align_vectors((0, 0, 1), (0.45, 0.9, 0)))
            forme.apply_translation((px, c - 0.9, z + 1.05))
        elif encre == "encre_bleue":
            forme = trimesh.creation.icosphere(subdivisions=3, radius=1.0)
            forme.apply_translation((px, c, z + 1.1))
        else:
            arc = [(px + math.cos(t), z + 0.1 + math.sin(t)) for t in np.linspace(0, math.pi, 24)]
            forme = extruder(arc, c - 1.0, c + 1.0)
        d.solide_rond(encre, forme)
        d.solide((avant + 0.5, c - 2.3, z), (dos - 0.6, c + 2.3, z + 2.3))
        d.solide((avant + 1.4, c - 3.1, z), (dos - 1.2, c + 3.1, z + 2.3))

    # Derrière : colonne à poches (entonnoir bleu) et récepteur de cartouches, comme sur la figure 7.
    x0 = dos + 0.05
    colonne_a_poches(d, x0, 2.8)
    d.boite("contreplaque", (x0, -4.7, 0), (x0 + 3.99, -0.1, 5.32))
    pose = d.pose.copy()
    d.pose = pose @ trimesh.transformations.rotation_matrix(math.pi, (0, 0, 1))
    quart_de_rond(d, -x0 - 3.6, -x0 - 0.1, 0.15, 4.65, 5.32, 3.4)
    d.pose = pose


def colonne_a_poches(d, x0, yc):
    l, p, h = 5.75, 3.25, 8.75
    y0, y1, x1 = yc - l / 2, yc + l / 2, x0 + p
    d.boite("contreplaque", (x0 + 0.08, y0 + 0.08, 0), (x1 - 0.08, y1 - 0.08, 8), sauf="z+ z-", solide=False)
    r = 0.4
    for mini, maxi in (((x0, y0), (x0 + r, y1)), ((x1 - r, y0), (x1, y1)),
                       ((x0 + r, y0), (x1 - r, y0 + r)), ((x0 + r, y1 - r), (x1 - r, y1))):
        d.boite("bleu", (*mini, 8), (*maxi, h))
        d.solide((*mini, 0), (*maxi, 8))
    fente = (x0 + 1.0, yc - 1.625, x1 - 1.0, yc + 1.625)
    d.entonnoir("bleu", (x0 + r, y0 + r, x1 - r, y1 - r), fente, h - 0.02, 7.6)
    d.entonnoir("bleu_fonce", fente, fente, 7.6, 5.5)
    d.plaque("fond_noir", ((fente[0], fente[1], 5.5), (fente[2], fente[1], 5.5),
                           (fente[2], fente[3], 5.5), (fente[0], fente[3], 5.5)))
    d.solide((x0, y0, 5.0), (x1, y1, 5.5))


def imprimante(d, x, y, angle):
    """Colonne à emballages (p. 58 à 63), cartouches et récepteur à rouleaux (p. 64 à 66)."""
    d.placer(x, -y, angle)
    e, h = 0.2, 11.81
    x0, x1, y0, y1 = -2.95, 2.95, 1.6, 6.32
    d.boite("contreplaque", (x0, y0, 0), (x1, y0 + e, h))
    d.boite("contreplaque", (x0, y1 - e, 0), (x1, y1, h))
    d.boite("contreplaque", (x1 - 0.5, y0 + e, 0), (x1 - 0.5 + e, y1 - e, h))
    d.boite("contreplaque", (x0 + 0.45, y0 + e, 0), (x0 + 0.45 + e, y1 - e, 2.5))
    d.boite("contreplaque", (x0 + 0.45, y0 + e, 6.0), (x0 + 0.45 + e, y1 - e, h))
    d.boite("jaune", (x0 + 0.2, y0 + e + 0.08, 2.5), (x0 + 0.42, y1 - e - 0.08, 6.1))
    d.cylindre("papier", (x0 + 0.3, (y0 + y1) / 2, 6.2), 0.12, 4.9, axe=(0, 1, 0), cotes=16)
    # Pile d'emballages vue du dessus.
    cx, cy = (x0 + 0.65 + x1 - 0.5) / 2, (y0 + y1) / 2
    d.boite("vert", (cx - 2.0, cy - 1.9, 9.6), (cx + 2.0, cy + 1.9, 10.6))
    d.boite("noir", (cx - 1.2, cy - 1.2, 10.6), (cx - 0.3, cy + 1.2, 10.63), solide=False)
    d.boite("noir", (cx + 0.3, cy - 1.2, 10.6), (cx + 1.2, cy + 1.2, 10.63), solide=False)
    # Récepteur de cartouches, à droite de la colonne vue de face.
    d.boite("contreplaque", (x0 + 0.6, y0 - 3.75, 0), (x1 - 1.0, y0, 2.0))
    quart_de_rond(d, x0 + 0.7, x1 - 1.1, y0 - 3.6, y0 - 0.05, 2.0, 3.5)
    # Récepteur à rouleaux : 8 x 4 x 9,25 po, bouche à 7 po. Le cahier de construction ne cote pas
    # sa place ; les figures 1 et 8 du cahier du défi le montrent derrière la colonne, bouche à droite.
    d.pose = d.pose @ trimesh.transformations.translation_matrix((x1 + 2.05, y1 - 4.0, 0)) \
        @ trimesh.transformations.rotation_matrix(math.pi / 2, (0, 0, 1))
    y0, y1, p = -2.0, 2.0, PAROI
    x0, x1 = -4.0, 4.0
    contour = ((x0, 0), (x1, 0), (x1, 9.0), (x0 + 4, 9.0), (x0 + 4, 7), (x0, 7))
    for ya in (y0, y1 - p):
        d.profil("contreplaque", contour, ya, ya + p)
        d.solide((x0, ya, 0), (x1, ya + p, 7))
    d.boite("contreplaque", (x0, y0 + p, 0), (x0 + p, y1 - p, 7))
    d.boite("contreplaque", (x0 + 4, y0, 9.0), (x1, y1, 9.25))
    d.boite("contreplaque", (x0 + 4, y0 + p, 7), (x0 + 4 + p, y1 - p, 9.0))
    d.solide((x0 + 4, y0, 0), (x1, y1, 9.0))
    d.profil("contreplaque", ((x0 + p, 5.75), (x0 + 4.4, 4.75), (x0 + 4.4, 5.0), (x0 + p, 6.0)), y0 + p, y1 - p)
    d.solide((x0 + p, y0 + p, 0), (x0 + 4, y1 - p, 5.2))
    d.boite("fond_noir", (x0 + 4.2, y0 + p, 4.8), (x0 + 4.25, y1 - p, 7), solide=False)


def distributeur(d, taille, x, y, angle):
    """Distributeur de cartouches (p. 70 à 72)."""
    d.placer(x, -y, angle)
    h, fente = (6.945, 3.8) if taille == "grand" else (3.669, 0.55)
    l, p, cap = 1.181, 1.772, 0.551
    d.boite("gris_fonce", (-p, -l, 0), (p, l, h - cap))
    d.boite("gris", (-p, -l, h - cap), (p, l, h))
    d.boite("fond_noir", (-p - 0.02, -0.69, fente), (-p + 0.01, 0.69, fente + 0.55), solide=False)
    d.boite("gris", (-p - 2.287, -0.738, h - cap - 0.45), (-p, 0.738, h - cap - 0.02))
    # Réservoir fendu : neuf cartouches mélangées, dont on voit les couleurs.
    cx = -p + 1.05
    tube = trimesh.creation.annulus(0.66, 0.756, 2.362, sections=48)
    tube.update_faces(np.abs(np.arctan2(*tube.triangles_center[:, (1, 0)].T)) > 0.32)
    tube.apply_translation((cx, 0, h + 1.181))
    dedans = tube.copy()
    dedans.invert()
    d.solide_rond("gris", tube)
    d.solide_rond("gris_fonce", dedans)
    encres = HASARD.permutation(["encre_rouge", "encre_verte", "encre_bleue"] * 3)
    for i, encre in enumerate(encres):
        d.cylindre(encre, (cx, 0, h + 0.13 + 0.255 * i), 0.625, 0.235, cotes=32)
    d.solide((cx - 0.7, -0.7, h), (cx + 0.7, 0.7, h + 2.362))
    for sx in (-1, 1):
        for sy in (-1, 1):
            d.boite("gris_fonce", (sx * 1.3 - 0.3, min(sy * l, sy * (l + 0.55)), 0),
                    (sx * 1.3 + 0.3, max(sy * l, sy * (l + 0.55)), 0.2), solide=False)


def etagere(d, x, y, angle):
    """Palettier (p. 82) : trois étages de 10 x 3,5 po, quatre goujons de 1/4 po."""
    d.placer(x, -y, angle)
    for z in (0, 3.748, 7.749):
        d.boite("contreplaque", (-1.75, -5, z), (1.75, 5, z + 0.251))
    for sx in (-1, 1):
        for sy in (-1, 1):
            cx, cy = sx * 1.25, sy * 4.5
            d.cylindre("pin", (cx, cy, 4.0), 0.128, 7.98, cotes=16)
            d.solide((cx - 0.11, cy - 0.11, 0.25), (cx + 0.11, cy + 0.11, 7.75))


def terrain(plan):
    d = Dessin()
    surface = plan["zones"]["surface_po"]
    avant = len(d.collisions)
    machine_a_papier(d, **plan["machine_a_papier"])
    four(d, **plan["four"])
    melangeur(d, **plan["melangeur"])
    imprimante(d, **plan["imprimante"])
    for reglage in plan["distributeur"]:
        distributeur(d, **reglage)
    for reglage in plan["etagere"]:
        etagere(d, **reglage)

    def vues_de_dessus(z_max):
        for pose, taille in d.collisions[avant:]:
            if pose[2, 3] - taille[2] / 2 < z_max:
                coins = np.array(((-1, -1), (1, -1), (1, 1), (-1, 1))) * taille[:2] / 2
                yield coins @ pose[:2, :2].T + pose[:2, 3]

    stations = list(vues_de_dessus(0.3))
    for numero in (0, 1):
        MATIERES[f"plancher_{numero + 1}"] = (plancher(numero, stations), 0.72, 0.0)
    avant = len(d.collisions)
    for numero in (0, 1):
        section(d, numero, surface)
    # Rivière : une nappe à 1/4 po du sol. Le vide de 5 3/4 po est réel.
    d.placer(0, 0)
    y0, y1 = -(LARGE + RIVIERE), -LARGE
    d.plaque("riviere", ((0, y0, SOL + 0.25), (LONG, y0, SOL + 0.25), (LONG, y1, SOL + 0.25), (0, y1, SOL + 0.25)),
             uv=((0, 0), (0, 1), (0.98, 1), (0.98, 0)))
    scene_sol(vues_de_dessus(SOL + 0.3)).save(MAILLAGES / "sol.png")
    return d


def ressources():
    """Objets que le robot manipule, chacun centré sur l'origine."""
    for nom, metal in (("ballot", False), ("ballot_metal", True)):
        MATIERES["face"] = (carton(metal), 0.85, 0.0)
        dessus = bois((190, 146, 96), 4, 90 + metal, cernes=2)
        for c in (0.27, 0.73):  # les feuillards passent aussi dessus et dessous
            a = int((c - 0.035) * dessus.width)
            dessus.paste((150, 156, 164) if metal else (232, 226, 210),
                         (a, 0, a + int(0.07 * dessus.width), dessus.height))
        MATIERES["dessus"] = (dessus, 0.85, 0.0)
        d = Dessin()
        carre = ((0, 0), (1, 0), (1, 1), (0, 1))
        for t in range(4):
            d.pose = trimesh.transformations.rotation_matrix(t * math.pi / 2, (0, 0, 1))
            d.plaque("face", ((-1, -1, -1), (1, -1, -1), (1, -1, 1), (-1, -1, 1)), uv=carre)
        d.pose = np.eye(4)
        d.plaque("dessus", ((-1, -1, 1), (1, -1, 1), (1, 1, 1), (-1, 1, 1)), uv=carre)
        d.plaque("dessus", ((-1, 1, -1), (1, 1, -1), (1, -1, -1), (-1, -1, -1)), uv=carre)
        d.exporter(MAILLAGES / f"{nom}.glb")

    # Poche : coussin de 2 3/4 x 2 3/4 x 3/4 po aux bords pincés.
    n = 25
    g = np.linspace(-1, 1, n)
    x, y = np.meshgrid(g, g, indexing="ij")
    bombe = 0.375 * np.clip((1 - x**4) * (1 - y**4), 0, 1) ** 0.6 + 0.02
    bombe *= 1 + 0.05 * np.sin(7 * x + 2) * np.cos(6 * y)
    rang = np.arange(n * n).reshape(n, n)
    a, b, c, e = (rang[:-1, :-1].ravel(), rang[1:, :-1].ravel(), rang[1:, 1:].ravel(), rang[:-1, 1:].ravel())
    dessus = np.concatenate((np.column_stack((a, b, c)), np.column_stack((a, c, e))))
    points = lambda s: np.column_stack((1.375 * x.ravel(), 1.375 * y.ravel(), s * bombe.ravel()))
    for nom, couleur in (("poche_rouge", (204, 44, 40)), ("poche_bleue", (36, 88, 196)), ("poche_jaune", (232, 184, 40))):
        MATIERES["poche"] = (couleur, 0.32, 0.0)
        d = Dessin()
        d.solide_rond("poche", trimesh.Trimesh(np.vstack((points(1), points(-1))),
                                               np.vstack((dessus, dessus[:, ::-1] + n * n))))
        d.exporter(MAILLAGES / f"{nom}.glb")

    d = Dessin()
    rouleau(d, (0, 0, 0), axe=(0, 0, 1))
    d.exporter(MAILLAGES / "rouleau.glb")

    # Masses supposées, en grammes. Les ballots font 2 po à 1/4 po près : trois tailles.
    boite = lambda x, y, z: f'<box size="{x * PO:.5f} {y * PO:.5f} {z * PO:.5f}"/>'
    for i, cotes in enumerate(((1.96, 2.04, 1.98), (2.05, 1.94, 2.03), (2.00, 2.02, 1.92)), 1):
        for nom, grammes in (("ballot", 35), ("ballot_metal", 90)):
            objet(f"{nom}_{i}", nom, grammes, boite(*cotes), cotes, [c / 2 for c in cotes])
    for couleur in ("rouge", "bleue", "jaune"):
        objet(f"poche_{couleur}", f"poche_{couleur}", 25, boite(2.6, 2.6, 0.75), (2.6, 2.6, 0.75))
    objet("rouleau", "rouleau", 40, f'<cylinder radius="{ROULEAU_D / 2 * PO:.5f}" length="{ROULEAU_L * PO:.5f}"/>',
          (ROULEAU_D * 0.9, ROULEAU_D * 0.9, ROULEAU_L))


def objet(nom, maillage, grammes, forme, cotes, echelle=(1, 1, 1)):
    """URDF d'une ressource : un seul lien, inertie d'un pavé plein."""
    m, (a, b, c) = grammes / 1000, (np.array(cotes) * PO) ** 2
    echelle = " ".join(f"{e:.4f}" for e in echelle)
    (ICI / f"meshes_terrain/{nom}.urdf").write_text(f"""<?xml version="1.0"?>
<robot name="{nom}"><link name="{nom}">
  <inertial><mass value="{m}"/><inertia ixx="{m * (b + c) / 12:.4e}" ixy="0" ixz="0" iyy="{m * (a + c) / 12:.4e}" iyz="0" izz="{m * (a + b) / 12:.4e}"/></inertial>
  <visual><geometry><mesh filename="{maillage}.glb" scale="{echelle}"/></geometry></visual>
  <collision><geometry>{forme}</geometry></collision>
</link></robot>
""", encoding="utf-8")


def urdf(d):
    lignes = ['<?xml version="1.0"?>',
              "<!-- Genere par generer_terrain.py a partir de terrain.toml : ne pas modifier. -->",
              '<robot name="terrain">', '  <link name="terrain">',
              '    <visual><geometry><mesh filename="meshes_terrain/terrain.glb"/></geometry></visual>']
    for pose, taille in d.collisions:
        xyz = " ".join(f"{v:.5f}" for v in pose[:3, 3] * PO)
        lacet = math.atan2(pose[1, 0], pose[0, 0])
        dim = " ".join(f"{v:.5f}" for v in taille * PO)
        lignes.append(f'    <collision><origin xyz="{xyz}" rpy="0 0 {lacet:.5f}"/>'
                      f'<geometry><box size="{dim}"/></geometry></collision>')
    return "\n".join([*lignes, "  </link>", "</robot>", ""])


def a_jour():
    """Vrai si terrain.urdf est plus récent que la disposition et que ce script."""
    sortie = ICI / "terrain.urdf"
    return sortie.exists() and sortie.stat().st_mtime > max(
        DISPOSITION.stat().st_mtime, Path(__file__).stat().st_mtime)


def main():
    plan = tomllib.loads(DISPOSITION.read_text(encoding="utf-8"))
    MAILLAGES.mkdir(exist_ok=True)
    matieres()
    d = terrain(plan)
    d.exporter(MAILLAGES / "terrain.glb")
    ressources()
    (ICI / "terrain.urdf").write_text(urdf(d), encoding="utf-8")
    triangles = sum(len(t) for morceaux in d.faces.values() for _, t, _, _ in morceaux)
    print(f"terrain.urdf : {len(d.collisions)} boîtes de collision, {triangles} triangles, {len(d.faces)} matières")


if __name__ == "__main__":
    main()
