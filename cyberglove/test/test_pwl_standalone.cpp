/* Copyright 2026 Robomantic / Gereon Buescher. SPDX-License-Identifier: GPL-2.0-only */
#include "cyberglove/calibration_pwl.h"
#include <cassert>
#include <cmath>
#include <limits>
#include <stdexcept>
using cyberglove_calibration::Point;
using cyberglove_calibration::evaluate;
using cyberglove_calibration::validate;
static void near(float a,float b) { if (!(std::fabs(a-b)<1.e-4f)) throw std::runtime_error("PWL test failure"); }
static void rejected(std::vector<Point> nodes) { bool threw=false; try { validate(nodes); } catch(const std::invalid_argument&) {threw=true;} if(!threw) throw std::runtime_error("Expected rejection"); }
int main() {
 const std::vector<Point> p{{.25f,10.f},{.5f,60.f}};
 near(evaluate(p,.375f),35.f);near(evaluate(p,0.f),-40.f);near(evaluate(p,1.f),160.f);near(evaluate(p,2.f),160.f);
 const std::vector<Point> q{{.1f,0.f},{.2f,40.f},{.3f,44.f},{.4f,45.f}};
 near(evaluate(q,.15f),20.f); near(evaluate(q,.25f),42.f);near(evaluate(q,.35f),44.5f);near(evaluate(q,1.f),45.f);
 const std::vector<Point> r{{.4f,45.f},{.3f,44.f},{.2f,40.f},{.1f,0.f}};
 near(evaluate(r,.15f),20.f);near(evaluate(r,0.f),0.f);near(evaluate(r,1.f),45.f);
 rejected({{.1f,0.f},{.1f,1.f}});rejected({{.1f,0.f},{.3f,1.f},{.2f,2.f}});
 rejected({{0.f,0.f},{1.1f,1.f}});rejected({{-.1f,0.f},{.5f,1.f}});
 rejected({{0.f,0.f},{.5f,std::numeric_limits<float>::quiet_NaN()}});
 bool threw=false;try { evaluate(q,std::numeric_limits<float>::infinity()); }catch(const std::invalid_argument&){threw=true;} if(!threw)throw std::runtime_error("Non-finite sample accepted");
}
