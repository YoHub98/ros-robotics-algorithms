import numpy as np
import cv2
import os
import argparse

def split_helper(img: np.ndarray):
    """
    Splits the image into three equal parts and returns the three parts.

    Args:
    - img: 2D array representing the image.

    Returns:
    - B: 2D array representing the top third of the image.
    - G: 2D array representing the middle third of the image.
    - R: 2D array representing the bottom third of the image.
    """
    assert (len(img.shape) == 2)

    # Split the image into three equal parts

    height = img.shape[0] // 3
    B = img[:height, :]
    G = img[height:2*height, :]
    R = img[2*height:3*height, :]
    
    return B, G, R

def align_images(r: np.ndarray, g: np.ndarray, b: np.ndarray) -> np.ndarray:
    """
    Aligns the provided RGB channels of an image based on feature-based image registration.
    
    Args:
    - r: 2D array representing the Red channel of the image.
    - g: 2D array representing the Green channel of the image (reference channel).
    - b: 2D array representing the Blue channel of the image.

    Returns:
    - aligned_image: 3D array representing the aligned RGB image.

    Workflow:
    1. Feature Detection and Matching:
        a. Detect keypoints and compute the descriptors using the provided feature detector (ORB).
        b. Match the descriptors between the channel and the reference channel g.
        c. Sort the matches based on match quality/distance.

    2. Estimate Transformation:
        a. Estimate the transformation (e.g., translation, rotation) that aligns the detected keypoints between the channel and the reference channel g.
           Use a method such as RANSAC for robust estimation.

    3. Apply Transformation:
        a. Use the obtained transformation matrix to warp the channels r and b to align them with the reference channel g.

    4. Merge Channels:
        a. Combine the aligned r, g, and b channels to create the resultant aligned RGB image.
    """
    assert (r.shape == g.shape == b.shape)

    # Initialize ORB detector
    orb = cv2.ORB_create()

    # Matcher
    bf = cv2.BFMatcher(cv2.NORM_HAMMING, crossCheck=True)

    def align_channel(channel, ref_channel):
        """
        Helper function to align a channel

        Args:
        - channel :  Candidate channel (Example R and B)
        - ref_channel : Reference channel (Example G)

        Returns:
        - aligned_channel: 3D array representing the aligned channel
        """
        # Find keypoints and descriptors
        kp1, des1 = orb.detectAndCompute(channel, None)
        kp2, des2 = orb.detectAndCompute(ref_channel, None)

        # Match descriptors
        matches = bf.match(des1, des2)
        matches = sorted(matches, key=lambda x: x.distance)

        # Extract location of good matches
        src_pts = np.float32([kp1[m.queryIdx].pt for m in matches]).reshape(-1, 1, 2)
        dst_pts = np.float32([kp2[m.trainIdx].pt for m in matches]).reshape(-1, 1, 2)

        # Find the transformation matrix
        matrix, _ = cv2.estimateAffinePartial2D(src_pts, dst_pts, method=cv2.RANSAC)

        # Warp the channel using the transformation matrix
        aligned_channel = cv2.warpAffine(channel, matrix, (channel.shape[1], channel.shape[0]), borderMode=cv2.BORDER_REPLICATE)
        return aligned_channel

    # Use green channel as reference and align
    aligned_r = align_channel(r, g)
    aligned_b = align_channel(b, g)

    # Merge the channels
    aligned_img = np.dstack([aligned_b, g, aligned_r])

    assert (aligned_img.shape == (g.shape[0], g.shape[1], 3) == (r.shape[0], r.shape[1], 3) == (b.shape[0], b.shape[1], 3))

    # Return aligned image
    return aligned_img


if __name__ == '__main__':
    """
    Feel free to test your function here.
    """
    parser = argparse.ArgumentParser()
    parser.add_argument('--input', type=str, required=True)
    parser.add_argument('--output', type=str, required=True)
    args = parser.parse_args()

    input_folder = os.path.abspath(args.input)
    output_folder = os.path.abspath(args.output)
    os.makedirs(output_folder, exist_ok=True)
    for idx, image_file in enumerate(sorted(os.listdir(input_folder)), start=1):
        image_path = os.path.join(input_folder, image_file)
        img = cv2.imread(image_path, cv2.IMREAD_GRAYSCALE)
        B, G, R = split_helper(img)
        aligned_img = align_images(R, G, B)
        aligned_img = np.clip(aligned_img, 0, 255).astype(np.uint8)
        cv2.imwrite(os.path.join(output_folder, f"test_aligned_{idx}.jpg"), aligned_img)
