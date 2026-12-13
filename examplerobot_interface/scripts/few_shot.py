"""Few-shot part recognition: learn a part from a handful of pictures, then tell which learned part an unknown
part is (or that it is none of them). Used by part_scanner.py, which takes the pictures with the robot's
wrist camera; this file has no ROS in it.

The method (metric-based few-shot learning, as in Prototypical Networks and SimpleShot):

  1. An embedding network turns a picture into a feature vector: a list of numbers that describes what is
     in the picture. The network was trained once, on millions of everyday photos (ImageNet), and is never
     trained again here. Pictures of the same object from similar viewpoints give similar vectors.

  2. Learning a part = storing the feature vectors of its pictures (its "support set") under its name.
     No training, so a part is learned in the time it takes to photograph it. Each picture is also turned
     in steps of 30 degrees and stored again, so the part is recognised however it lies on the table.

  3. Classifying an unknown part: photograph it the same way (the "query" pictures) and compare each query
     vector with every stored vector by cosine similarity (1 = same direction, 0 = unrelated). A part's
     score is, for each query picture, the similarity of its closest stored picture of that part, averaged
     over the query pictures. The best-scoring part wins, unless its score is below a threshold: then the
     part is reported as unknown.

The library is a folder with a subfolder per part: its feature vectors (features.npy) and the pictures
they came from (view_*.png, to look at).
"""
import os

import numpy as np
from PIL import Image

CROP = 340           # the middle CROP x CROP pixels of each picture are used (see crop)
ROTATIONS = range(0, 360, 30)  # each straight-down support picture is also stored turned by these angles [deg]
DEFAULT_THRESHOLD = 0.85       # a best score below this means "unknown part" (see classify). Measured with
                               # few_shot_eval.py on the weld parts (two runs, 30 tests): the right part scored
                               # 0.815 to 0.932, parts that were not learned 0.752 to 0.864; 0.85 got the most
                               # right. Measure again for other parts, cameras or tools.


# ------------------------------------------------------------------ 1. pictures to feature vectors

class Embedder:
    """The embedding network: a ResNet-50 trained on ImageNet, with its last layer (which picks one of the
    1000 ImageNet classes) removed, so it outputs the 2048 numbers that layer would have used."""

    name = 'resnet50-imagenet'

    def __init__(self):
        import torch          # imported here so that the rest of this file works without PyTorch
        import torchvision
        self.torch = torch
        self.device = 'cuda' if torch.cuda.is_available() else 'cpu'
        weights = torchvision.models.ResNet50_Weights.IMAGENET1K_V2
        self.network = torchvision.models.resnet50(weights=weights)
        self.network.fc = torch.nn.Identity()       # drop the classifier: keep the features
        self.network.eval().to(self.device)
        self.preprocess = weights.transforms()      # resize to 224 x 224 and normalise as in training

    def __call__(self, images):
        """Feature vectors (one row per image), each scaled to length 1 so that the dot product of two of
        them is their cosine similarity."""
        batch = self.torch.stack([self.preprocess(image) for image in images]).to(self.device)
        with self.torch.no_grad():
            features = self.network(batch).cpu().numpy()
        return features / np.linalg.norm(features, axis=1, keepdims=True)


# ------------------------------------------------------------------ 2. the pictures

def crop(image, angle=0):
    """The middle CROP x CROP pixels of a camera image (a PIL image), first turned by angle degrees about
    its centre. The camera looks at the middle of the part, so the middle is the part; the crop's size is
    fixed, so a bigger part fills more of it (the size of a part is part of what is learned). Turning the
    picture of a camera that looks straight down is the same as turning the part under it; cropping the
    middle after turning leaves out the corners that turning brings in from outside the picture."""
    if angle:
        image = image.rotate(angle, resample=Image.BILINEAR)
    w, h = image.size
    left, top = (w - CROP) // 2, (h - CROP) // 2
    return image.crop((left, top, left + CROP, top + CROP))


def support_pictures(images, straight_down):
    """The pictures stored for a part: each crop, and the straight-down ones (straight_down[i] is True)
    turned in ROTATIONS steps too."""
    pictures = []
    for image, down in zip(images, straight_down):
        pictures += [crop(image, angle) for angle in (ROTATIONS if down else [0])]
    return pictures


# ------------------------------------------------------------------ 3. the library of learned parts

class PartLibrary:
    def __init__(self, folder, embedder_name):
        """Open (or start) the library in folder. Feature vectors from different networks cannot be
        compared, so a library remembers which network made it and refuses another."""
        self.folder = folder
        os.makedirs(folder, exist_ok=True)
        model_file = os.path.join(folder, 'model.txt')
        if os.path.exists(model_file):
            stored = open(model_file).read().strip()
            if stored != embedder_name:
                raise ValueError(f'{folder} was made with {stored}, not {embedder_name}')
        else:
            open(model_file, 'w').write(embedder_name + '\n')
        self.parts = {}  # name -> (number of stored pictures) x (feature length) array
        for name in sorted(os.listdir(folder)):
            path = os.path.join(folder, name, 'features.npy')
            if os.path.exists(path):
                self.parts[name] = np.load(path)

    def learn(self, name, features, pictures):
        """Store a part: its feature vectors and the pictures they came from. Learning a name again
        replaces it."""
        part_folder = os.path.join(self.folder, name)
        os.makedirs(part_folder, exist_ok=True)
        for old in os.listdir(part_folder):
            os.remove(os.path.join(part_folder, old))
        np.save(os.path.join(part_folder, 'features.npy'), features)
        for i, picture in enumerate(pictures):
            picture.save(os.path.join(part_folder, f'view_{i:02d}.png'))
        self.parts[name] = features

    def forget(self, name):
        part_folder = os.path.join(self.folder, name)
        for old in os.listdir(part_folder):
            os.remove(os.path.join(part_folder, old))
        os.rmdir(part_folder)
        del self.parts[name]

    def scores(self, query):
        """How much the query pictures (feature vectors, one per row) look like each learned part, best
        first: [(name, score)]. For each part: the cosine similarity of every query picture with every
        stored picture of the part (a matrix product, as the vectors have length 1); the best match of
        each query picture; averaged over the query pictures."""
        result = []
        for name, support in self.parts.items():
            similarity = query @ support.T              # rows: query pictures, columns: stored pictures
            result.append((name, float(similarity.max(axis=1).mean())))
        return sorted(result, key=lambda pair: -pair[1])

    def classify(self, query, threshold=DEFAULT_THRESHOLD):
        """The name of the part the query pictures show, or None if no learned part scores threshold or
        more; and all the scores."""
        ranking = self.scores(query)
        if not ranking or ranking[0][1] < threshold:
            return None, ranking
        return ranking[0][0], ranking
