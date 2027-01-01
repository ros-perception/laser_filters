Filters
=======

All the filters are ``filters::FilterBase<sensor_msgs::msg::LaserScan>`` plugins, used as the ``type`` of a filter of the chain.
Unless said otherwise, a filter keeps the size of the scan, and removes a beam by setting its range to NaN.

Set all the parameters without a default: a parameter that is not set is 0, ``false`` or empty, without an error.

Each section links to the example of the ``examples`` directory, when there is one.

.. contents::
   :local:
   :depth: 1

Range and intensity
-------------------

``laser_filters/LaserScanRangeFilter``
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

Replaces the ranges at or below ``lower_threshold``, and at or above ``upper_threshold``. Example: ``range_filter_example.yaml``.

.. list-table::
   :header-rows: 1
   :widths: 30 10 15 45

   * - Parameter
     - Type
     - Default
     - Description
   * - ``lower_threshold``
     - double
     - ``0.0``
     - Ranges at or below it are replaced with ``lower_replacement_value``.
   * - ``upper_threshold``
     - double
     - ``0.0``
     - Ranges at or above it are replaced with ``upper_replacement_value``. Always set it: with 0, every range is replaced (see :ref:`Known issues`).
   * - ``use_message_range_limits``
     - bool
     - ``false``
     - Use the ``range_min`` and ``range_max`` of each scan as the thresholds.
   * - ``lower_replacement_value``
     - double
     - ``0.0``
     - Use ``.nan`` in YAML to remove the beams, and ``-.inf`` for minus infinity.
   * - ``upper_replacement_value``
     - double
     - ``0.0``
     - Use ``.nan`` in YAML to remove the beams, and ``.inf`` for infinity.

``laser_filters/LaserScanIntensityFilter``
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

Removes the beams with an intensity at or below ``lower_threshold``, or at or above ``upper_threshold``. Example: ``intensity_filter_example.yaml``.

.. list-table::
   :header-rows: 1
   :widths: 30 10 15 45

   * - Parameter
     - Type
     - Default
     - Description
   * - ``lower_threshold``
     - double
     - ``8000.0``
     -
   * - ``upper_threshold``
     - double
     - ``100000.0``
     -
   * - ``invert``
     - bool
     - ``false``
     - Remove the beams between the thresholds instead.
   * - ``filter_override_range``
     - bool
     - ``true``
     - Set the range of the removed beams to NaN.
   * - ``filter_override_intensity``
     - bool
     - ``false``
     - Set the intensity of the removed beams to 0, and of the others to 1.
   * - ``disp_histogram``
     - int
     - ``1``
     - If not 0, print a histogram of the intensities of every scan on the standard output. Set it to 0 in most cases.

Angle
-----

``laser_filters/LaserScanAngularBoundsFilter``
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

Keeps only the beams from ``lower_angle`` to ``upper_angle``, in radians.
The scan gets shorter: ``angle_min``, ``angle_max`` and the stamp are updated. Example: ``angular_filter_example.yaml``.

.. list-table::
   :header-rows: 1
   :widths: 30 10 15 45

   * - Parameter
     - Type
     - Default
     - Description
   * - ``lower_angle``
     - double
     - none
     -
   * - ``upper_angle``
     - double
     - none
     -

``laser_filters/LaserScanAngularBoundsFilterInPlace``
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

The opposite of ``LaserScanAngularBoundsFilter``, without changing the size of the scan:
removes the beams between ``lower_angle`` and ``upper_angle`` by setting their range to ``range_max + 1``, and their intensity to 0.

.. list-table::
   :header-rows: 1
   :widths: 30 10 15 45

   * - Parameter
     - Type
     - Default
     - Description
   * - ``lower_angle``
     - double
     - none
     -
   * - ``upper_angle``
     - double
     - none
     -
   * - ``replace_with_nan``
     - bool
     - ``false``
     - Set the range to NaN instead of ``range_max + 1``.

``laser_filters/LaserScanSectorFilter``
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

Removes the beams inside a sector, from ``angle_min`` to ``angle_max`` and from ``range_min`` to ``range_max``,
by setting their range to ``range_max + 1`` of the scan, and their intensity to 0.
If ``angle_max`` is smaller than ``angle_min``, the sector goes through the back, across ±pi. Example: ``sector_filter_example.yaml``.

.. list-table::
   :header-rows: 1
   :widths: 30 10 15 45

   * - Parameter
     - Type
     - Default
     - Description
   * - ``angle_min``, ``angle_max``
     - double
     - none
     - The angles of the sector, in radians.
   * - ``range_min``, ``range_max``
     - double
     - none
     - The ranges of the sector, in meters.
   * - ``clear_inside``
     - bool
     - none
     - Remove the beams inside the sector. If false, remove the beams outside.
   * - ``invert``
     - bool
     - none
     - If true, remove the beams outside, whatever ``clear_inside`` says.

``laser_filters/LaserScanMaskFilter``
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

Removes beams by index, with a list of indices for each ``frame_id``, for example to hide parts of the robot. Example: ``mask_filter_example.yaml``.

.. list-table::
   :header-rows: 1
   :widths: 30 10 15 45

   * - Parameter
     - Type
     - Default
     - Description
   * - ``masks.<frame_id>``
     - double array
     - none
     - The indices to remove from the scans of ``<frame_id>``. Scans of other frames are not changed, with a warning.

``laser_filters/LaserScanBinningFilter``
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

Resamples a 360 degree scan into ``num_bins`` beams. Bins without a beam are NaN.
The scan must have intensities (see :ref:`Known issues`). Example: ``bin_filter_example.yaml``.

.. list-table::
   :header-rows: 1
   :widths: 30 10 15 45

   * - Parameter
     - Type
     - Default
     - Description
   * - ``num_bins``
     - int
     - none
     - 360 for one bin per degree. If not set, the filter aborts (see :ref:`Known issues`).

Geometry
--------

These filters project the scan to points with tf2. They need the transform from the frame of the scan to their frame, at the stamp of the scan.

``laser_filters/LaserScanBoxFilter``
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

Removes the points inside a box, for example the robot itself. Example: ``box_filter_example.yaml``.

.. list-table::
   :header-rows: 1
   :widths: 30 10 15 45

   * - Parameter
     - Type
     - Default
     - Description
   * - ``box_frame``
     - string
     - none
     - The frame of the box.
   * - ``min_x``, ``max_x``, ``min_y``, ``max_y``, ``min_z``, ``max_z``
     - double
     - none
     - The limits of the box, in ``box_frame``.
   * - ``invert``
     - bool
     - ``false``
     - Remove the points outside the box instead.

If the transform is not available within 1 second, the scan is dropped, with a warning. The filter blocks the chain during that second.

``laser_filters/LaserScanPolygonFilter``
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

Removes the points inside a polygon, in the plane of ``polygon_frame``. Example: ``polygon_filter_example.yaml``.

.. list-table::
   :header-rows: 1
   :widths: 30 10 15 45

   * - Parameter
     - Type
     - Default
     - Description
   * - ``polygon``
     - string
     - none
     - The points of the polygon, like ``'[[0.0, 0.5], [2.0, 0.5], [2.0, -0.5], [0.0, -0.5]]'``. Can be changed at runtime with ``ros2 param set``.
   * - ``polygon_frame``
     - string
     - none
     - The frame of the polygon.
   * - ``invert``
     - bool
     - ``false``
     - Remove the points outside the polygon instead.
   * - ``polygon_padding``
     - double
     - ``0.0``
     - Move each point of the polygon away from the axes by this distance, in meters.
   * - ``footprint_topic``
     - string
     - ``base_footprint_exclude``
     - A ``geometry_msgs/msg/Polygon`` topic to replace the polygon. A new polygon is used from the next scan.

The filter also publishes the polygon, as a ``geometry_msgs/msg/PolygonStamped``, on ``polygon``.
If the transform is not available, the scan is dropped.

``laser_filters/StaticLaserScanPolygonFilter``
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

The same as ``LaserScanPolygonFilter``, faster, for a laser that doesn't move relative to ``polygon_frame``:
the polygon is transformed to the frame of the laser once, and the beams are tested in that frame.
It has one more parameter, ``transform_timeout``: how long to wait for that transform, in seconds. Set it: if not set, it is 0.

``laser_filters/LaserScanFootprintFilter``
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

Removes the points inside a square around ``base_link``, from ``-inscribed_radius`` to ``inscribed_radius`` in x and y.
Prefer ``LaserScanBoxFilter`` or ``LaserScanPolygonFilter``, which can use any frame and shape. Example: ``footprint_filter_example.yaml``.

.. list-table::
   :header-rows: 1
   :widths: 30 10 15 45

   * - Parameter
     - Type
     - Default
     - Description
   * - ``inscribed_radius``
     - double
     - none
     - Half the side of the square, in meters.

Noise
-----

``laser_filters/ScanShadowsFilter``
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

Removes the "veiling" points that lasers measure at the edges of objects, between the object and the background.
For each pair of beams up to ``window`` apart, it computes the angle between the laser ray and the line that joins both points.
If the angle is below ``min_angle`` or above ``max_angle``, the point is a shadow: the ``neighbors`` beams around it that are farther away are removed.
Example: ``shadow_filter_example.yaml``.

.. list-table::
   :header-rows: 1
   :widths: 30 10 15 45

   * - Parameter
     - Type
     - Default
     - Description
   * - ``min_angle``
     - double
     - none
     - In degrees, from 0 to 90. 10 is a common value.
   * - ``max_angle``
     - double
     - none
     - In degrees, from 90 to 180. 170 is a common value.
   * - ``window``
     - int
     - none
     - How many beams apart to compare.
   * - ``neighbors``
     - int
     - ``0``
     - How many beams around a shadow to remove.
   * - ``remove_shadow_start_point``
     - bool
     - ``false``
     - Remove the point where the shadow starts too.

If ``neighbors`` or ``remove_shadow_start_point`` are not set, the filter logs an error, but uses the default.

``laser_filters/LaserScanSpeckleFilter``
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

Removes isolated points, closer than ``max_range``, that don't have enough neighbors.

.. list-table::
   :header-rows: 1
   :widths: 30 10 15 45

   * - Parameter
     - Type
     - Default
     - Description
   * - ``filter_type``
     - int
     - none
     - ``0``: a point is kept if it is part of ``filter_window`` consecutive beams whose ranges differ by less than ``max_range_difference``.
       ``1``: a point is kept if it has at least ``filter_window`` neighbors closer than ``max_range_difference``, in meters.
   * - ``max_range``
     - double
     - none
     - Points farther away are always kept.
   * - ``max_range_difference``
     - double
     - none
     - In meters.
   * - ``filter_window``
     - int
     - none
     - See ``filter_type``.

The shipped speckle example is for ROS 1 (see :ref:`Known issues`). This configuration works:

.. code-block:: yaml

   scan_to_scan_filter_chain:
     ros__parameters:
       filter1:
         name: speckle_filter
         type: laser_filters/LaserScanSpeckleFilter
         params:
           filter_type: 0
           max_range: 2.0
           max_range_difference: 0.1
           filter_window: 2

``laser_filters/LaserScanReflectionFilter``
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

Removes the reflections near the lidar: points that are near, weak and narrow, all three.
With a chain of the other filters, a beam is removed as soon as one of them removes it, so they can't ask for the three together.

If ``fixed_frame`` is set, a point that earlier scans also saw at the same place, from somewhere else, is kept: a thin dark chair leg stays where it is when the robot moves, a reflection travels with it.
This only keeps more points, it never removes more. Without a transform, the filter goes on with the scans alone. Example: ``reflection_filter_example.yaml``.

.. list-table::
   :header-rows: 1
   :widths: 30 10 15 45

   * - Parameter
     - Type
     - Default
     - Description
   * - ``max_intensity``
     - double
     - none, must be set
     - Echoes above it are never removed. It depends on the lidar. A scan without intensities is not filtered.
   * - ``max_range``
     - double
     - ``0.7``
     - Nothing farther away is removed, in meters.
   * - ``max_width``
     - double
     - ``0.03``
     - A weak object narrower than it is a reflection, in meters.
   * - ``sure_width``
     - double
     - ``0.08``
     - A weak object at least this wide is always kept, in meters.
   * - ``min_scans``
     - int
     - ``3``
     - An object between both widths is kept once it has been at the same place for this many scans in a row.
   * - ``fixed_frame``
     - string
     - empty
     - A frame that doesn't move with the robot, like ``odom``. If empty, only the scans are used.
   * - ``memory``
     - double
     - ``5.0``
     - With ``fixed_frame``: how long the earlier scans are kept, in seconds.
   * - ``min_motion``
     - double
     - ``0.10``
     - With ``fixed_frame``: how far the lidar must have moved since an earlier scan to use it, in meters.

``laser_filters/ScanBlobFilter``
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

Finds small objects, like the legs of a person, and keeps only one beam at the center of each one.
A blob is a run of more than ``min_points`` valid beams between NaN or negative ranges, so it is used after a filter that removes the background, like ``ScanShadowsFilter``.
All the other ranges are made negative. Example: ``scan_blob_filter_example.yaml``.

.. list-table::
   :header-rows: 1
   :widths: 30 10 15 45

   * - Parameter
     - Type
     - Default
     - Description
   * - ``max_radius``
     - double
     - none
     - Larger blobs are not objects, in meters.
   * - ``min_points``
     - int
     - none
     - Smaller blobs are noise.

``laser_filters/InterpolationFilter``
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

Replaces the ranges at or below ``range_min``, or at or above ``range_max``, of the scan with the average of the valid ranges on both sides.
NaN ranges are not replaced. It has no parameters.

Median
------

``laser_filters/LaserScanMedianSpatialFilter``
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

Replaces each range with the median of the ``window_size`` beams around it.
If most beams of the window are NaN, or infinity, the range becomes NaN, or infinity. Example: ``median_spatial_filter_example.yaml``.

.. list-table::
   :header-rows: 1
   :widths: 30 10 15 45

   * - Parameter
     - Type
     - Default
     - Description
   * - ``window_size``
     - int
     - none
     - Number of beams. An even size is increased by one.

``laser_filters/LaserArrayFilter``
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

Runs the ranges, and the intensities, of each beam over time through chains of ``filters`` multi-channel filters,
for example the median of the last scans with ``filters/MultiChannelMedianFilterFloat``. Example: ``median_filter_example.yaml``.

.. list-table::
   :header-rows: 1
   :widths: 30 10 15 45

   * - Parameter
     - Type
     - Default
     - Description
   * - ``range_filter_chain.filter1``...
     -
     -
     - The filters for the ranges.
   * - ``intensity_filter_chain.filter1``...
     -
     -
     - The filters for the intensities.

``laser_filters/LaserMedianFilter`` is deprecated: use ``LaserArrayFilter``.
