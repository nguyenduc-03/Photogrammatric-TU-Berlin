# Exercise 3 - Camera Calibration

## 1. Image Acquisition and Control Point Measurements (Slide 27)

### Calibration Object

Three stacked LEGO storage boxes (yellow, blue and pink) were selected as the calibration object.

| Parameter | Value |
|---|---|
| Width | 50 cm |
| Depth | 25 cm |
| Total height without studs | 45 cm |
| Individual box height | 15 cm |
| Drawer width | 23 cm |
| Drawer height | 14 cm |
| Horizontal outer margin | 1 cm |
| Upper drawer margin | 0.8 cm |
| Lower drawer margin (calculated) | 0.2 cm |
| Distance between drawers | 2 cm |
| Drawer recession | 0 cm |

### Camera Information

| Parameter | Value |
|---|---|
| Camera | Apple iPhone 14 Pro Max |
| Lens | Main camera (1×) |
| Image resolution | 3024 × 4032 pixels |
| Equivalent focal length | 24 mm |
| Aperture | f/1.78 |
| ISO | 640 |
| Exposure time | 1/50 s |

### Coordinate System

The origin (0, 0, 0) is located at the bottom front-left corner of the yellow storage box.

- X-axis: from left to right.
- Y-axis: from front to back.
- Z-axis: from bottom to top.

All object coordinates are expressed in centimetres.

### Measurement Precision

A total of 28 control points were used: 12 outer corners and layer boundary points, 8 blue drawer corners and 8 pink drawer corners.

The 3D object coordinates are stored in `points.txt`. The corresponding 2D image coordinates were selected manually in the calibration image in the same order.

The measurement precision is limited by the measuring instrument, the rounded corners and the alignment of the stacked boxes.

## 2. Interpretation of the Projection Matrix (Slide 36)

### Geometric Meaning of the Parameters

| Parameter | Result | Geometric meaning |
|---|---:|---|
| Principal distance | 3161.76 px | Distance between the projection centre and image plane in pixel units. |
| Skew | 89.435° | Angle between the image coordinate axes. |
| Aspect ratio | 1.004413 | Ratio of vertical to horizontal image scaling. |
| Principal point | (1677.19, 2015.33) px | Intersection of the optical axis with the image plane. |
| Omega | −116.643° | Rotation about the X-axis. |
| Phi | 31.559° | Rotation about the Y-axis. |
| Kappa | 12.479° | Rotation about the Z-axis. |
| Camera location | (−26.27, −58.57, 69.46) cm | Position of the projection centre in the object coordinate system. |

### Evaluation of Calibration Quality

The calculated skew angle and aspect ratio are close to their ideal values of 90° and 1, respectively. The principal point deviates from the image centre by approximately 165 pixels horizontally and 0.67 pixels vertically.

The estimated camera position is consistent with the acquisition setup. Possible sources of error include measurement inaccuracies, manual point selection, rounded corners, imperfect box alignment and lens distortion.

Overall, the calibration results are physically plausible, although the accuracy was not evaluated quantitatively using reprojection errors.

All seven provided unit tests passed successfully.
