"""Segmentación común y dos clasificadores de color; entrada RGB, uint8."""
import numpy as np
from scipy import ndimage

NAMES = ('rojo', 'verde', 'azul')
PIGMENTS = np.array([[190, 47, 35], [42, 155, 54], [39, 71, 184]])

def features(rgb):
    c = np.asarray(rgb, dtype=float)
    return (c / np.maximum(c.sum(axis=-1, keepdims=True), 1))[..., :2]

def training(seed=861):
    rng = np.random.default_rng(seed)
    samples = []
    for color in PIGMENTS:
        gains = rng.uniform(.67, 1.33, (600, 3))
        light = rng.uniform(.45, 1.2, (600, 1))
        rgb = np.clip(color * gains * light + rng.normal(0, 6, (600, 3)), 0, 255)
        samples.append(features(rgb))
    return [(s.mean(axis=0), np.linalg.inv(np.cov(s.T)), np.linalg.slogdet(np.cov(s.T))[1]) for s in samples]

MODEL = training()

def classify(rgb, method):
    if method == 'clasico':
        return NAMES[int(np.argmax(rgb))]
    f = features(rgb)
    scores = [(f-m) @ p @ (f-m) + logdet for m, p, logdet in MODEL]
    return NAMES[int(np.argmin(scores))]

def detect(image, method='ia'):
    rgb = image.astype(np.int16)
    sat = rgb.max(2) - rgb.min(2)
    mask = (sat > 34) & (sat > .24 * rgb.max(2))
    out = []
    # Separar colores dominantes antes de componentes; el clasificador final
    # mantiene el método clásico o el estadístico elegido.
    dominant=rgb.argmax(axis=2)
    for channel in range(3):
        boxes,_=ndimage.label(ndimage.binary_opening(mask & (dominant==channel),iterations=1))
        for i,box in enumerate(ndimage.find_objects(boxes),1):
            if box is None: continue
            ys,xs=np.nonzero(boxes[box]==i)
            if not 30<=len(xs)<=2600: continue
            ys+=box[0].start; xs+=box[1].start
            out.append((classify(np.median(rgb[ys,xs],axis=0),method),float(xs.mean()),float(ys.mean())))
    return out
