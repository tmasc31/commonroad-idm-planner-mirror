# Changelog

## [0.3.0]
- Added yaw rate to state
- Changed steering angle computation to method based on yaw-rate
- Changed wheelbase rear to entire wheelbase in easy API
- Bugfix limiting decelerating to velocity of zero but not below

## [0.2.1]
- Added steering angle approximation as state based on KST
- Changed control input calculation, now based on approx. steering angle

## [0.1.1]
Updated dependencies for numpy >= 2.0.

## [0.0.1]
Initial release.
