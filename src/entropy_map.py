"""
Author  : Charles STELANDRE
Date    : 19/10/2025
Contact : charles.stelandre@ecam.fr

This code takes a given .yaml file to compute the entropy of a map given as a .pgm image.
Usage   : Change the yaml_file variable with the name of the .yaml file. 
WARNING : Make sure the .yaml and .pgm files are in the same folder, 
          preferably in the same directory as this script.
"""
import yaml
import numpy as np
from PIL import Image
import matplotlib.pyplot as plt

def load_map_yaml(yaml_path):
    """Load map metadata from the .yaml file."""
    with open(yaml_path, 'r') as f:
        map_data = yaml.safe_load(f)
    return map_data

def load_pgm_image(pgm_path):
    """Load .pgm map image and return as numpy array."""
    img = Image.open(pgm_path)
    img = img.convert('L')  # To ensure grayscale (so that we only get values between 0 to 255)
    return np.array(img)

def compute_entropy(probabilities):
    """Compute Shannon entropy of occupancy probabilities."""
    eps = 1e-7  # We define this to avoid log(0)
    p = np.clip(probabilities, eps, 1 - eps)
    H = -(p*np.log2(p) + (1 - p)*np.log2(1 - p))
    return H

def map_entropy(yaml_path):
    """Find the map's entropy from the .yaml file"""
    # Load metadata
    meta = load_map_yaml(yaml_path)
    pgm_path = meta['image']
    # Load image
    img = load_pgm_image(pgm_path)

    # Convert pixel intensities to occupancy probabilities (0 = occupied, 1 = free) for the whole image
    probs = img.astype(np.float32)/255.0
    # Mark unknown cells on the whole image
    unknown_mask = (img>250) & (img<255) # Found with trial and error
    probs[unknown_mask] = 0.5

    # Compute entropy
    entropy_map = compute_entropy(probs)
    # We can remove exclude unknowns using a mask
    valid_mask = (img<254)
    total_entropy = np.sum(entropy_map[valid_mask])
    mean_entropy = np.mean(entropy_map[valid_mask])

    print(f"Total map entropy: {total_entropy:.2f} bits")
    print(f"Mean entropy per cell: {mean_entropy:.4f} bits")

    # Optional: visualize entropy map
    plt.xlabel("x-coordinate")
    plt.ylabel("y-coordinate")
    plt.imshow(entropy_map, cmap='inferno')
    plt.title("Map Entropy (per cell)")
    plt.colorbar(label='Entropy [bits]')
    plt.show()
    return total_entropy, mean_entropy, entropy_map

yaml_file = "LI104true.yaml"  # Replace with your actual path
map_entropy(yaml_file)