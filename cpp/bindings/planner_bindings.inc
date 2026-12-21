  // ---------------- Frenet lattice planner (Step 5) ----------------
  using carla_plan::CostWeights;
  using carla_plan::Evaluation;
  using carla_plan::FeasibilityLimits;
  using carla_plan::FrenetPlanner;
  using carla_plan::FrenetState;
  using carla_plan::LatticeParams;
  using carla_plan::PlanResult;
  using carla_plan::PolyTrajectory;
  using carla_plan::Reject;
  using carla_plan::Trajectory;
  using carla_plan::TrajectoryPoint;
  // ---------------- prediction + collision checking (Step 6) ----------------
  using carla_plan::CollisionParams;
  using carla_plan::Corridor;
  using carla_plan::MotionModel;
  using carla_plan::ObstacleState;
  using carla_plan::PredictedPose;
  using carla_plan::Prediction;
  using carla_plan::PredictionParams;
  const double nan = std::numeric_limits<double>::quiet_NaN();

  py::class_<FrenetState>(m, "FrenetState")
      .def(py::init([](double s, double s_d, double s_dd, double d, double d_d, double d_dd) {
             return FrenetState{s, s_d, s_dd, d, d_d, d_dd};
           }),
           py::arg("s") = 0.0, py::arg("s_d") = 0.0, py::arg("s_dd") = 0.0, py::arg("d") = 0.0,
           py::arg("d_d") = 0.0, py::arg("d_dd") = 0.0)
      .def_readwrite("s", &FrenetState::s)
      .def_readwrite("s_d", &FrenetState::s_d)
      .def_readwrite("s_dd", &FrenetState::s_dd)
      .def_readwrite("d", &FrenetState::d)
      .def_readwrite("d_d", &FrenetState::d_d)
      .def_readwrite("d_dd", &FrenetState::d_dd)
      .def("__repr__", [](const FrenetState& f) {
        return "FrenetState(s=" + std::to_string(f.s) + ", s_d=" + std::to_string(f.s_d) +
               ", d=" + std::to_string(f.d) + ", d_d=" + std::to_string(f.d_d) + ")";
      });

  py::class_<TrajectoryPoint>(m, "TrajectoryPoint")
      .def_readonly("t", &TrajectoryPoint::t)
      .def_readonly("s", &TrajectoryPoint::s)
      .def_readonly("d", &TrajectoryPoint::d)
      .def_readonly("x", &TrajectoryPoint::x)
      .def_readonly("y", &TrajectoryPoint::y)
      .def_readonly("yaw", &TrajectoryPoint::yaw)
      .def_readonly("kappa", &TrajectoryPoint::kappa)
      .def_readonly("v", &TrajectoryPoint::v)
      .def_readonly("a", &TrajectoryPoint::a);

  py::class_<PolyTrajectory>(m, "PolyTrajectory")
      .def("x", &PolyTrajectory::x, py::arg("t"))
      .def("dx", &PolyTrajectory::dx, py::arg("t"))
      .def("ddx", &PolyTrajectory::ddx, py::arg("t"))
      .def("dddx", &PolyTrajectory::dddx, py::arg("t"))
      .def_property_readonly("duration", &PolyTrajectory::duration)
      .def("squared_jerk_integral", &PolyTrajectory::squared_jerk_integral);

  py::class_<Trajectory>(m, "Trajectory")
      .def_readonly("lat", &Trajectory::lat)   // d(t) quintic: lets a replan start exactly on this plan
      .def_readonly("lon", &Trajectory::lon)   // s(t) quartic (or quintic if stopping)
      .def_readonly("d_target", &Trajectory::d_target)
      .def_readonly("v_target", &Trajectory::v_target)
      .def_readonly("T", &Trajectory::T)
      .def_readonly("T_lat", &Trajectory::T_lat)
      .def_readonly("stopping", &Trajectory::stopping)
      .def_readonly("points", &Trajectory::points)
      // N x 9 numpy array: t, s, d, x, y, yaw, kappa, v, a  (one copy, cheap to plot or to feed MPC)
      .def("as_array", [](const Trajectory& tr) {
        const auto n = static_cast<py::ssize_t>(tr.points.size());
        py::array_t<double> arr({n, static_cast<py::ssize_t>(9)});
        auto a = arr.mutable_unchecked<2>();
        for (py::ssize_t i = 0; i < n; ++i) {
          const auto& p = tr.points[static_cast<std::size_t>(i)];
          const double row[9] = {p.t, p.s, p.d, p.x, p.y, p.yaw, p.kappa, p.v, p.a};
          for (py::ssize_t j = 0; j < 9; ++j) a(i, j) = row[j];
        }
        return arr;
      });

  py::class_<LatticeParams>(m, "LatticeParams")
      .def(py::init<>())
      .def_readwrite("d_targets", &LatticeParams::d_targets)
      .def_readwrite("durations", &LatticeParams::durations)
      .def_readwrite("speed_deltas", &LatticeParams::speed_deltas)
      .def_readwrite("stop_durations", &LatticeParams::stop_durations)
      .def_readwrite("horizon", &LatticeParams::horizon)
      .def_readwrite("dt", &LatticeParams::dt);

  py::class_<FrenetPlanner>(m, "FrenetPlanner")
      .def(py::init<LatticeParams>(), py::arg("params"))
      .def("generate", &FrenetPlanner::generate, py::arg("path"), py::arg("start"),
           py::arg("v_desired"), py::arg("s_stop") = nan);

  m.def("cartesian_to_frenet_state", &carla_plan::cartesian_to_frenet_state, py::arg("path"),
        py::arg("x"), py::arg("y"), py::arg("yaw"), py::arg("v"), py::arg("a"), py::arg("s_lo"),
        py::arg("s_hi"));

  py::class_<FeasibilityLimits>(m, "FeasibilityLimits")
      .def(py::init<>())
      .def_readwrite("v_max", &FeasibilityLimits::v_max)
      .def_readwrite("a_max", &FeasibilityLimits::a_max)
      .def_readwrite("a_min", &FeasibilityLimits::a_min)
      .def_readwrite("kappa_max", &FeasibilityLimits::kappa_max)
      .def_readwrite("a_lat_max", &FeasibilityLimits::a_lat_max)
      .def_readwrite("d_min", &FeasibilityLimits::d_min)
      .def_readwrite("d_max", &FeasibilityLimits::d_max);

  py::class_<CostWeights>(m, "CostWeights")
      .def(py::init<>())
      .def_readwrite("k_jerk", &CostWeights::k_jerk)
      .def_readwrite("k_time", &CostWeights::k_time)
      .def_readwrite("k_offset", &CostWeights::k_offset)
      .def_readwrite("k_speed", &CostWeights::k_speed)
      .def_readwrite("k_lat", &CostWeights::k_lat)
      .def_readwrite("k_lon", &CostWeights::k_lon)
      .def_readwrite("k_proximity", &CostWeights::k_proximity);

  py::enum_<Reject>(m, "Reject")
      .value("NONE", Reject::None)
      .value("SPEED", Reject::Speed)
      .value("ACCEL", Reject::Accel)
      .value("CURVATURE", Reject::Curvature)
      .value("LATERAL_ACCEL", Reject::LateralAccel)
      .value("LATERAL_BOUND", Reject::LateralBound)
      .value("REVERSE", Reject::Reverse)
      .value("PAST_STOP", Reject::PastStop)
      .value("COLLISION", Reject::Collision);

  py::class_<Evaluation>(m, "Evaluation")
      .def_readonly("feasible", &Evaluation::feasible)
      .def_readonly("reason", &Evaluation::reason)
      .def_readonly("bad_index", &Evaluation::bad_index)
      .def_readonly("cost", &Evaluation::cost)
      .def_readonly("c_lat", &Evaluation::c_lat)
      .def_readonly("c_lon", &Evaluation::c_lon)
      .def_readonly("c_prox", &Evaluation::c_prox)
      .def_readonly("min_clearance", &Evaluation::min_clearance)
      .def_readonly("obstacle_id", &Evaluation::obstacle_id);

  py::class_<ObstacleState>(m, "ObstacleState")
      .def(py::init([](int id, double x, double y, double yaw, double v, double yaw_rate,
                       double length, double width, double lane_yaw) {
             ObstacleState o;
             o.id = id; o.x = x; o.y = y; o.yaw = yaw; o.v = v; o.yaw_rate = yaw_rate;
             o.length = length; o.width = width; o.lane_yaw = lane_yaw;
             return o;
           }),
           py::arg("id") = -1, py::arg("x") = 0.0, py::arg("y") = 0.0, py::arg("yaw") = 0.0,
           py::arg("v") = 0.0, py::arg("yaw_rate") = 0.0, py::arg("length") = 4.5,
           py::arg("width") = 2.0, py::arg("lane_yaw") = std::numeric_limits<double>::quiet_NaN())
      .def_readwrite("id", &ObstacleState::id)
      .def_readwrite("x", &ObstacleState::x)
      .def_readwrite("y", &ObstacleState::y)
      .def_readwrite("yaw", &ObstacleState::yaw)
      .def_readwrite("v", &ObstacleState::v)
      .def_readwrite("yaw_rate", &ObstacleState::yaw_rate)
      .def_readwrite("length", &ObstacleState::length)
      .def_readwrite("width", &ObstacleState::width)
      .def_readwrite("lane_yaw", &ObstacleState::lane_yaw);

  py::class_<PredictedPose>(m, "PredictedPose")
      .def_readonly("t", &PredictedPose::t)
      .def_readonly("x", &PredictedPose::x)
      .def_readonly("y", &PredictedPose::y)
      .def_readonly("yaw", &PredictedPose::yaw);

  py::class_<Prediction>(m, "Prediction")
      .def_readonly("id", &Prediction::id)
      .def_readonly("length", &Prediction::length)
      .def_readonly("width", &Prediction::width)
      .def_readonly("poses", &Prediction::poses);

  py::enum_<MotionModel>(m, "MotionModel")
      .value("CONSTANT_VELOCITY", MotionModel::ConstantVelocity)
      .value("CTRV", MotionModel::CTRV);

  py::class_<PredictionParams>(m, "PredictionParams")
      .def(py::init<>())
      .def_readwrite("model", &PredictionParams::model)
      .def_readwrite("horizon", &PredictionParams::horizon)
      .def_readwrite("dt", &PredictionParams::dt)
      .def_readwrite("max_yaw_rate", &PredictionParams::max_yaw_rate)
      .def_readwrite("yaw_rate_decay", &PredictionParams::yaw_rate_decay)
      .def_readwrite("lane_align", &PredictionParams::lane_align);

  m.def("predict", &carla_plan::predict, py::arg("obstacle"), py::arg("params"));
  m.def("predict_all", &carla_plan::predict_all, py::arg("obstacles"), py::arg("params"));

  py::class_<CollisionParams>(m, "CollisionParams")
      .def(py::init<>())
      .def_readwrite("ego_length", &CollisionParams::ego_length)
      .def_readwrite("ego_width", &CollisionParams::ego_width)
      .def_readwrite("rear_to_center", &CollisionParams::rear_to_center)
      .def_readwrite("n_circles", &CollisionParams::n_circles)
      .def_readwrite("safety_margin", &CollisionParams::safety_margin)
      .def_readwrite("soft_distance", &CollisionParams::soft_distance);

  // ---------------- lane-aware corridor (Step 7) ----------------
  py::class_<Corridor>(m, "Corridor")
      .def(py::init([](std::vector<double> s, std::vector<double> lo, std::vector<double> hi) {
             if (s.size() != lo.size() || s.size() != hi.size())
               throw py::value_error("Corridor: s, lo, hi must have the same length");
             for (std::size_t i = 1; i < s.size(); ++i)
               if (!(s[i] > s[i - 1])) throw py::value_error("Corridor: s must be strictly increasing");
             return Corridor{std::move(s), std::move(lo), std::move(hi)};
           }),
           py::arg("s") = std::vector<double>{}, py::arg("lo") = std::vector<double>{},
           py::arg("hi") = std::vector<double>{})
      .def_readonly("s", &Corridor::s)
      .def_readonly("lo", &Corridor::lo)
      .def_readonly("hi", &Corridor::hi)
      .def("bounds", [](const Corridor& c, double s) {
        double lo = 0.0, hi = 0.0;
        c.bounds(s, lo, hi);
        return py::make_tuple(lo, hi);
      }, py::arg("s"));

  py::class_<PlanResult>(m, "PlanResult")
      .def_readonly("candidates", &PlanResult::candidates)  // copies all candidates: plots only
      .def_readonly("evals", &PlanResult::evals)
      .def_readonly("best", &PlanResult::best)
      .def_readonly("n_feasible", &PlanResult::n_feasible)
      .def("best_trajectory", [](const PlanResult& r) -> py::object {  // cheap: one copy, or None
        if (r.best < 0) return py::none();
        return py::cast(r.candidates[static_cast<std::size_t>(r.best)]);
      });

  m.def("plan", &carla_plan::plan, py::arg("planner"), py::arg("path"), py::arg("start"),
        py::arg("v_desired"), py::arg("d_ref"), py::arg("limits"), py::arg("weights"),
        py::arg("s_stop") = nan, py::arg("predictions") = std::vector<Prediction>{},
        py::arg("collision") = CollisionParams{}, py::arg("corridor") = Corridor{});

    // ---- IDM car following (7.3) ----
    py::class_<carla_plan::IdmParams>(m, "IdmParams")
        .def(py::init<>())
        .def_readwrite("v0", &carla_plan::IdmParams::v0)
        .def_readwrite("T", &carla_plan::IdmParams::T)
        .def_readwrite("s0", &carla_plan::IdmParams::s0)
        .def_readwrite("a", &carla_plan::IdmParams::a)
        .def_readwrite("b", &carla_plan::IdmParams::b)
        .def_readwrite("delta", &carla_plan::IdmParams::delta)
        .def_readwrite("a_min", &carla_plan::IdmParams::a_min);
    py::class_<carla_plan::IdmRollout>(m, "IdmRollout")
        .def_readonly("t", &carla_plan::IdmRollout::t)
        .def_readonly("s", &carla_plan::IdmRollout::s)
        .def_readonly("v", &carla_plan::IdmRollout::v)
        .def_readonly("a", &carla_plan::IdmRollout::a);
    m.def("idm_desired_gap", &carla_plan::idm_desired_gap,
          py::arg("v"), py::arg("v_lead"), py::arg("params") = carla_plan::IdmParams());
    m.def("idm_accel", &carla_plan::idm_accel,
          py::arg("v"), py::arg("v_lead"), py::arg("gap"), py::arg("params") = carla_plan::IdmParams());
    m.def("idm_rollout", &carla_plan::idm_rollout,
          py::arg("s_ego_front"), py::arg("v_ego"), py::arg("lead_s"), py::arg("lead_v"),
          py::arg("horizon") = 5.0, py::arg("dt") = 0.1, py::arg("params") = carla_plan::IdmParams());
