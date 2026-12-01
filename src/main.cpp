/*
 * GNU GENERAL PUBLIC LICENSE
 *
 * Copyright (C) 2017-2026
 * Created by Leonardo Parisi (leonardo.parisi[at]gmail.com)
 *
 * This program is free software: you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation, either version 3 of the License.
 *
 * This program is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE. See the
 * GNU General Public License for more details.
 *
 * You should have received a copy of the GNU General Public License
 * along with this program.  If not, see <https://www.gnu.org/licenses/>.
 */

/**
 * MPL example.
 *
 * Build:  make example
 * Run:    ~/bin/mpl [-n points] [-s noise]     (~/bin/mpl -h for the usage)
 *
 * The program needs no input data. A rigid object, a cloud of 3D points, is
 * rotated and moved to an unknown pose and observed by two cameras; the image
 * points are noisy. The program triangulates the object from the two views,
 * recovers its pose with a rigid alignment and reports how far the result is
 * from the truth. It goes through the three parts of the library: core
 * (options, timing), vision (cameras, projection, triangulation) and math
 * (rotations, Kabsch, statistics, histograms).
 */

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>

#include <vector>

#include <mpl/mpl.hpp>

//*****************************************************************************
// makeCamera
//*****************************************************************************
// A camera with a 1000x800 sensor (10 micron pixels) and a 50 mm lens, at 10
// meters from the origin and looking at it. "yaw" (radians) moves the camera
// around the vertical axis: the translation is given in the camera frame, so
// the origin stays on the optical axis.
static mpl::vision::camera_t makeCamera(double yaw) {

  mpl::vision::camera_t camera;

  camera.setSensor(1000, 800, 1e-5, true);
  camera.setFocalLength(0.05);
  camera.setRotationAngle(0.0, yaw, 0.0);
  camera.setTranslation(0.0, 0.0, 10.0);

  return camera;

}

//*****************************************************************************
// toMat
//*****************************************************************************
// Kabsch wants the points as the columns of a 3xN CV_64F matrix.
static cv::Mat toMat(const std::vector<cv::Point3d> & points) {

  cv::Mat mat(3, (int)points.size(), CV_64F);

  for(int i=0; i<mat.cols; ++i) {
    mat.at<double>(0,i) = points[(size_t)i].x;
    mat.at<double>(1,i) = points[(size_t)i].y;
    mat.at<double>(2,i) = points[(size_t)i].z;
  }

  return mat;

}

//*****************************************************************************
// main
//*****************************************************************************
int main(int argc, const char * argv[]) {

  // core: command-line options, each with a default value
  mpl::opt::addProgram("mpl", "MPL example", "Triangulate a rigid object from two noisy views and recover its pose.");
  mpl::opt::add("n points", "number of points of the object", mpl::opt::HAVE_ARGUMENT, mpl::opt::NO_MANDATORY, "500");
  mpl::opt::add("s noise",  "noise on the image points, in pixels", mpl::opt::HAVE_ARGUMENT, mpl::opt::NO_MANDATORY, "0.5");

  // no option is mandatory: without arguments the program runs with the
  // defaults. "-h" is added by the library and prints the usage
  mpl::opt::init(argc, argv);

  const int    pointsNum = mpl::opt::getInt("n");
  const double noise     = mpl::opt::getReal("s");

  if(pointsNum < 3 || noise < 0.0) {
    fprintf(stderr, "the object needs at least 3 points, and the noise cannot be negative\n");
    return EXIT_FAILURE;
  }

  mpl::timer_t<> clock;

  clock.tick();

  cv::RNG rng(12345);

  // the object in its own frame: points in a cube with a side of one meter
  std::vector<cv::Point3d> object((size_t)pointsNum);

  for(auto & point : object)
    point = cv::Point3d(rng.uniform(-0.5, 0.5), rng.uniform(-0.5, 0.5), rng.uniform(-0.5, 0.5));

  // math: the pose to recover, a rotation of 30 and 20 degrees around z and x
  // followed by a translation
  const cv::Mat rotation = mpl::geometry::computeRotationalMatrixInZ(mpl::angles::radians(30.0)) *
                           mpl::geometry::computeRotationalMatrixInX(mpl::angles::radians(20.0));

  const cv::Mat translation = cv::Mat_<double>({3,1}, {0.2, -0.1, 0.4});

  const cv::Mat moved = rotation * toMat(object) + cv::repeat(translation, 1, pointsNum);

  // vision: two cameras looking at the object from the two sides, about 4
  // meters apart
  const mpl::vision::camera_t left  = makeCamera(+0.2);
  const mpl::vision::camera_t right = makeCamera(-0.2);

  const cv::Mat P1 = left.getProjectionMatrix();
  const cv::Mat P2 = right.getProjectionMatrix();

  // project every point on the two images, add the noise, triangulate it back
  std::vector<cv::Point3d> reconstructed((size_t)pointsNum);

  for(int i=0; i<pointsNum; ++i) {

    const cv::Point3d point(moved.at<double>(0,i), moved.at<double>(1,i), moved.at<double>(2,i));

    cv::Point2d x1 = mpl::vision::reproject<double>(point, P1);
    cv::Point2d x2 = mpl::vision::reproject<double>(point, P2);

    x1 += cv::Point2d(rng.gaussian(noise), rng.gaussian(noise));
    x2 += cv::Point2d(rng.gaussian(noise), rng.gaussian(noise));

    mpl::vision::reconstruct(x1, P1, x2, P2, reconstructed[(size_t)i]);

  }

  // math: Kabsch finds the rotation that takes the object onto the
  // reconstructed points, and the displacement T of its barycenter
  cv::Mat R, T;

  mpl::kabsch::solve(toMat(object), toMat(reconstructed), R, T);

  // angle of the rotation that is left between the estimate and the truth
  const cv::Mat residual = R * rotation.t();

  const double angleError = std::acos(std::min(1.0, (cv::trace(residual)[0] - 1.0) * 0.5));

  // put the object in the estimated pose and measure, point by point, how far
  // it is from the true one
  const cv::Mat objectMat = toMat(object);

  cv::Mat barycenter;

  cv::reduce(objectMat, barycenter, 1, cv::REDUCE_AVG);

  const cv::Mat estimated = R * (objectMat - cv::repeat(barycenter, 1, pointsNum)) + cv::repeat(barycenter + T, 1, pointsNum);

  std::vector<double> errors((size_t)pointsNum);   // millimeters

  for(int i=0; i<pointsNum; ++i)
    errors[(size_t)i] = cv::norm(estimated.col(i) - moved.col(i)) * 1000.0;

  // math: statistics of the errors
  double stddev = 0.0;

  const double mean   = mpl::statistic::avg(errors, &stddev);
  const double median = mpl::statistic::median(errors);

  clock.tock();

  printf("object of %d points, image noise %.2f pixels\n\n", pointsNum, noise);

  printf("rotation error:  %.4f degrees\n", mpl::angles::degrees(angleError));
  printf("position error:  mean %.3f mm, median %.3f mm, stddev %.3f mm\n\n", mean, median, stddev);

  // math: histogram of the errors as a fraction of the largest one, in bins
  // of 10% (the first bin of histo_t holds the values equal to the maximum)
  const double largest = *std::max_element(errors.begin(), errors.end());

  mpl::statistic::histo_t histogram;

  for(double error : errors)
    if(largest > 0.0) histogram.add(error / largest);

  printf("distribution of the position error (largest: %.3f mm)\n", largest);

  for(size_t bin=histogram.histo.size()-1; bin>=1; --bin) {

    const double from = (double)(histogram.histo.size() - 1 - bin) * 0.1;

    // the largest error itself goes in the last row
    const int count = histogram.histo[bin] + (bin == 1 ? histogram.histo[0] : 0);

    printf("  %3.0f%% - %3.0f%%  %4d  ", from * 100.0, (from + 0.1) * 100.0, count);

    for(int k=0; k<(int)std::lround(60.0 * count / pointsNum); ++k) printf("#");

    printf("\n");

  }

  printf("\ndone in %lld ms\n", (long long)clock.duration().count());

  return EXIT_SUCCESS;

}
