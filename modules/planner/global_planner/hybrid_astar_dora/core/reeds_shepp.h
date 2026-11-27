/*********************************************************************
* Software License Agreement (BSD License)
*
*  Copyright (c) 2010, Rice University
*  All rights reserved.
*
*  Redistribution and use in source and binary forms, with or without
*  modification, are permitted provided that the following conditions
*  are met:
*
*   * Redistributions of source code must retain the above copyright
*     notice, this list of conditions and the following disclaimer.
*   * Redistributions in binary form must reproduce the above
*     copyright notice, this list of conditions and the following
*     disclaimer in the documentation and/or other materials provided
*     with the distribution.
*   * Neither the name of the Rice University nor the names of its
*     contributors may be used to endorse or promote products derived
*     from this software without specific prior written permission.
*
*  THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS
*  "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT
*  LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS
*  FOR A PARTICULAR PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE
*  COPYRIGHT OWNER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT,
*  INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING,
*  BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES;
*  LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER
*  CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT
*  LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN
*  ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
*  POSSIBILITY OF SUCH DAMAGE.
*********************************************************************/

/* Author: Mark Moll (OMPL). Ported to plain SE2 without OMPL base classes. */

#ifndef HYBRID_ASTAR_REEDS_SHEPP_H
#define HYBRID_ASTAR_REEDS_SHEPP_H

namespace hybrid_astar
{
struct SE2
{
    double x = 0, y = 0, yaw = 0;
};

// Reeds-Shepp shortest paths (J.A. Reeds and L.A. Shepp, 1990) for a car with the given minimum
// turning radius that can drive forwards and in reverse. Computes all 48 path words, takes the shortest.
class ReedsShepp
{
public:
    explicit ReedsShepp(double turning_radius) : rho_(turning_radius) {}

    // Length (m) of the shortest Reeds-Shepp path from a to b.
    double distance(const SE2& a, const SE2& b) const;

    // Pose at arc-length fraction t in [0, 1] on the shortest path a -> b (yaw wrapped to [-pi, pi]).
    // *dir (optional): direction of motion at that point, +1 forward, -1 reverse.
    SE2 interpolate(const SE2& a, const SE2& b, double t, int* dir = nullptr) const;

private:
    double rho_;
};
}  // namespace hybrid_astar

#endif
