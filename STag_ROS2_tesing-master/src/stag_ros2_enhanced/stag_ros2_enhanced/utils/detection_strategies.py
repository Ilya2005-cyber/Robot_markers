"""
Detection Strategies for Different STag Marker Types

This module implements detection strategies for all STag marker variants:
- HD (High Definition): Standard black and white markers
- HG (Hue Greyscale): Color/grayscale markers (detects on original + inverted)
- HC (High Capacity): RGB channel-based markers
- HO (High Occlusion): Occlusion-resistant markers with rotated channels
"""

import numpy as np
import stag
import cv2


class STagDetector:
    """STag marker detector supporting multiple marker types"""
    
    def __init__(self, marker_type='HD17', error_correction=-1):
        """
        Initialize detector for specified marker type.
        
        Args:
            marker_type: Type of marker (HD17, HG13, HC21, HO17, etc.)
            error_correction: Error correction level (-1 for auto/maximum)
        """
        self.marker_type = marker_type.upper()
        self.error_correction = error_correction
        self._validate_marker_type()
        self._parse_hamming_distance()
        
    def _validate_marker_type(self):
        """Validate that marker type is supported"""
        valid_prefixes = ['HD', 'HG', 'HC', 'HO']
        
        if not any(self.marker_type.startswith(prefix) for prefix in valid_prefixes):
            raise ValueError(
                f"Unsupported marker type: {self.marker_type}\n"
                f"Valid types: HD, HG, HC, HO (e.g., HD17, HG13)"
            )
    
    def _parse_hamming_distance(self):
        """Extract hamming distance from marker type string"""
        try:
            if self.marker_type.startswith('HD'):
                self.hamming = int(self.marker_type.replace('HD', ''))
            elif self.marker_type.startswith('HG'):
                self.hamming = int(self.marker_type.replace('HG', ''))
            elif self.marker_type.startswith('HC'):
                self.hamming = int(self.marker_type.replace('HC', ''))
            elif self.marker_type.startswith('HO'):
                self.hamming = int(self.marker_type.replace('HO', ''))
            else:
                raise ValueError(f"Cannot parse hamming distance from: {self.marker_type}")
        except ValueError as e:
            raise ValueError(f"Invalid marker type format: {self.marker_type}. {e}")
    
    def detect_hd_markers(self, image):
        """
        Detect standard HD (High Definition) markers.
        
        Args:
            image: Input image (BGR or grayscale)
            
        Returns:
            tuple: (corners, ids, rejected_corners)
        """
        corners, ids, rejected = stag.detectMarkers(
            image,
            self.hamming,
            errorCorrection=self.error_correction
        )
        return corners, ids, rejected
    
    def detect_hg_markers(self, image):
        """
        Detect HG (Hue Greyscale) markers.
        Detects on both original and inverted images.
        
        Args:
            image: Input image (BGR or grayscale)
            
        Returns:
            tuple: (corners, ids, rejected_corners)
        """
        # Detection on original image
        corners1, ids1, rejected1 = stag.detectMarkers(
            image,
            self.hamming,
            errorCorrection=self.error_correction
        )
        
        # Detection on inverted image
        inverse = 255 - image
        corners2, ids2, rejected2 = stag.detectMarkers(
            inverse,
            self.hamming,
            errorCorrection=self.error_correction
        )
        
        # Merge results
        corners = corners1 + corners2
        
        # Merge IDs
        if len(ids1) > 0 and len(ids2) > 0:
            ids = np.concatenate((ids1, ids2), axis=0)
        elif len(ids1) > 0:
            ids = ids1
        else:
            ids = ids2
        
        # Merge rejected
        rejected = rejected1 + rejected2
        
        return corners, ids, rejected
    
    def detect_hc_markers(self, image):
        """
        Detect HC (High Capacity) markers.
        Detects on each RGB channel separately.
        
        Args:
            image: Input image (must be BGR color)
            
        Returns:
            tuple: (corners, ids, rejected_corners)
        """
        if len(image.shape) != 3:
            raise ValueError("HC markers require color (BGR) image")
        
        # Split into RGB channels
        b, g, r = image[:, :, 0], image[:, :, 1], image[:, :, 2]
        
        # Detect on each channel
        r_corners, r_ids, r_rejected = stag.detectMarkers(
            r,
            self.hamming,
            errorCorrection=self.error_correction
        )
        g_corners, g_ids, g_rejected = stag.detectMarkers(
            g,
            self.hamming,
            errorCorrection=self.error_correction
        )
        b_corners, b_ids, b_rejected = stag.detectMarkers(
            b,
            self.hamming,
            errorCorrection=self.error_correction
        )
        
        # For simplified version, return red channel detections
        # Full implementation would merge overlapping markers
        # TODO: Implement proper multi-channel marker merging
        return r_corners, r_ids, r_rejected
    
    def detect_ho_markers(self, image):
        """
        Detect HO (High Occlusion) markers.
        Detects on each RGB channel and merges all detections.
        
        Args:
            image: Input image (must be BGR color)
            
        Returns:
            tuple: (corners, ids, rejected_corners)
        """
        if len(image.shape) != 3:
            raise ValueError("HO markers require color (BGR) image")
        
        # Split into RGB channels
        b, g, r = image[:, :, 0], image[:, :, 1], image[:, :, 2]
        
        # Detect on each channel
        r_corners, r_ids, r_rejected = stag.detectMarkers(
            r,
            self.hamming,
            errorCorrection=self.error_correction
        )
        g_corners, g_ids, g_rejected = stag.detectMarkers(
            g,
            self.hamming,
            errorCorrection=self.error_correction
        )
        b_corners, b_ids, b_rejected = stag.detectMarkers(
            b,
            self.hamming,
            errorCorrection=self.error_correction
        )
        
        # Merge all detections
        all_corners = r_corners + g_corners + b_corners
        
        # Merge IDs
        id_list = []
        if len(r_ids) > 0:
            id_list.append(r_ids)
        if len(g_ids) > 0:
            id_list.append(g_ids)
        if len(b_ids) > 0:
            id_list.append(b_ids)
        
        if id_list:
            all_ids = np.concatenate(id_list, axis=0)
        else:
            all_ids = np.array([])
        
        # Merge rejected
        all_rejected = r_rejected + g_rejected + b_rejected
        
        return all_corners, all_ids, all_rejected
    
    def detect(self, image):
        """
        Detect markers based on the configured marker type.
        
        Args:
            image: Input image (BGR)
            
        Returns:
            tuple: (corners, ids, rejected_corners)
        """
        if self.marker_type.startswith('HD'):
            return self.detect_hd_markers(image)
        elif self.marker_type.startswith('HG'):
            return self.detect_hg_markers(image)
        elif self.marker_type.startswith('HC'):
            return self.detect_hc_markers(image)
        elif self.marker_type.startswith('HO'):
            return self.detect_ho_markers(image)
        else:
            raise ValueError(f"Unknown marker type: {self.marker_type}")


def draw_detections(image, corners, ids, rejected=None, show_rejected=True, marker_type=None):
    """
    Draw detected markers on image.
    
    Args:
        image: Input image
        corners: Detected marker corners
        ids: Detected marker IDs
        rejected: Rejected marker candidates (optional)
        show_rejected: Whether to draw rejected markers
        marker_type: Marker type being detected (e.g., 'HD17', 'HG17') - passed but not drawn here
        
    Returns:
        Image with drawn markers
    """
    output = image.copy()
    
    # Draw detected markers in green
    if len(corners) > 0 and ids is not None and len(ids) > 0:
        stag.drawDetectedMarkers(output, corners, ids, border_color=(0, 255, 0))
        
        # Add marker ID text
        for i, corner in enumerate(corners):
            if i < len(ids):
                # Calculate center
                center = corner[0].mean(axis=0).astype(int)
                marker_id = ids[i][0]
                
                # Draw ID text
                text = f"ID:{marker_id}"
                font = cv2.FONT_HERSHEY_SIMPLEX
                font_scale = 0.6
                thickness = 2
                
                # Get text size for background
                (text_w, text_h), _ = cv2.getTextSize(text, font, font_scale, thickness)
                
                # Draw black background
                cv2.rectangle(
                    output,
                    (center[0] - 5, center[1] - text_h - 5),
                    (center[0] + text_w + 5, center[1] + 5),
                    (0, 0, 0),
                    -1
                )
                
                # Draw white text
                cv2.putText(
                    output,
                    text,
                    (center[0], center[1]),
                    font,
                    font_scale,
                    (255, 255, 255),
                    thickness
                )
    
    # Draw rejected markers in red
    if show_rejected and rejected is not None and len(rejected) > 0:
        stag.drawDetectedMarkers(output, rejected, border_color=(0, 0, 255))
    
    return output


def calculate_marker_centers(corners):
    """
    Calculate center points of detected markers.
    
    Args:
        corners: Marker corners from detection
        
    Returns:
        List of (x, y) center coordinates
    """
    centers = []
    for corner in corners:
        center = corner[0].mean(axis=0)
        centers.append(center)
    return centers


def filter_duplicate_detections(corners, ids, distance_threshold=10.0):
    """
    Filter out duplicate marker detections based on center proximity.
    
    Args:
        corners: Detected marker corners
        ids: Detected marker IDs
        distance_threshold: Maximum distance to consider markers as duplicates
        
    Returns:
        tuple: (filtered_corners, filtered_ids)
    """
    if len(corners) == 0:
        return corners, ids
    
    # Calculate centers
    centers = calculate_marker_centers(corners)
    
    # Track which markers to keep
    keep = [True] * len(corners)
    
    # Compare all pairs
    for i in range(len(centers)):
        if not keep[i]:
            continue
        for j in range(i + 1, len(centers)):
            if not keep[j]:
                continue
            
            # Calculate distance
            dist = np.linalg.norm(centers[i] - centers[j])
            
            # If too close, mark as duplicate
            if dist < distance_threshold:
                keep[j] = False
    
    # Filter results
    filtered_corners = tuple([corners[i] for i in range(len(corners)) if keep[i]])
    filtered_ids = np.array([ids[i] for i in range(len(ids)) if keep[i]])
    
    return filtered_corners, filtered_ids
