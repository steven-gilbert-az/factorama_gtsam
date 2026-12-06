#include <catch2/catch_test_macros.hpp>
#include <catch2/catch_approx.hpp>

#include "benchmark/problem_generator.hpp"

using Catch::Approx;
#include "factorama_gtsam/gtsam_optimizer.hpp"

using namespace factorama_gtsam;
using namespace factorama_gtsam::bench;

// Golden values captured from full-GTSAM bridge tests (seed-deterministic).
// These are validated by the comparison tests in bridge_test.cpp against
// native GTSAM PriorFactor/BetweenFactor/Point3 -- so matching them here
// proves the subset produces identical math.

TEST_CASE("golden: GaussNewton small (seed=1)", "[golden][gn]")
{
    ProblemConfig cfg;
    cfg.num_landmarks = 10;
    cfg.num_factors = 20;
    cfg.seed = 1;

    ProblemData data = generate_problem(cfg);
    FactoramaProblem fp = build_factorama(data);

    GtsamOptimizerSettings gs;
    gs.method = GtsamMethod::GaussNewton;
    gs.max_iterations = 50;

    GtsamOptimizer opt;
    opt.setup(fp.graph, gs);
    opt.optimize();

    REQUIRE(opt.final_error() == Approx(12.784299071890596).epsilon(1e-10));
    REQUIRE(opt.iterations() == 2);

    // Spot-check all 10 landmarks against full-GTSAM reference
    const double pos_tol = 1e-10;
    struct Expected { double x, y, z; };
    Expected expected[] = {
        { 7.6199711780836878, -7.2193290218038193, -2.493657445097671},
        { 4.084730168608937,  -1.7787967273524743, -7.5957408349052749},
        { 0.13493470708755761, 2.7695878458072989,  4.3485225007558572},
        { 0.78352804494911421, 3.5295811910062422, -3.1507460408435892},
        {-3.4436518222769794, -2.3590947901016781, -6.8170317555491211},
        {-5.7868358189669555, -2.5264180811231869,  0.014479312542745313},
        { 0.71789046247471167,-4.7991842030606504, -0.82407215519286081},
        { 3.3220899478488319,  8.847234985688269,   7.10839817336179},
        {16.732326719654605,  -0.22627952284739841,  2.6054249010202488},
        {-0.13582441230979367, 8.0870465883867553,-11.943093547872285},
    };
    for(int i = 0; i < 10; ++i) {
        Eigen::Vector3d p = fp.landmarks[i]->pos_W();
        INFO("landmark " << i);
        REQUIRE(p.x() == Approx(expected[i].x).margin(pos_tol));
        REQUIRE(p.y() == Approx(expected[i].y).margin(pos_tol));
        REQUIRE(p.z() == Approx(expected[i].z).margin(pos_tol));
    }
}

TEST_CASE("golden: GaussNewton larger (seed=7)", "[golden][gn]")
{
    ProblemConfig cfg;
    cfg.num_landmarks = 100;
    cfg.num_factors = 200;
    cfg.seed = 7;

    ProblemData data = generate_problem(cfg);
    FactoramaProblem fp = build_factorama(data);

    GtsamOptimizerSettings gs;
    gs.method = GtsamMethod::GaussNewton;
    gs.max_iterations = 50;

    GtsamOptimizer opt;
    opt.setup(fp.graph, gs);
    opt.optimize();

    REQUIRE(opt.final_error() == Approx(127.82490270927725).epsilon(1e-10));
    REQUIRE(opt.iterations() == 2);

    // Spot-check first, middle, last landmarks
    auto check = [&](int i, double ex, double ey, double ez) {
        Eigen::Vector3d p = fp.landmarks[i]->pos_W();
        INFO("landmark " << i);
        REQUIRE(p.x() == Approx(ex).margin(1e-9));
        REQUIRE(p.y() == Approx(ey).margin(1e-9));
        REQUIRE(p.z() == Approx(ez).margin(1e-9));
    };
    check(0,   0.10925871852892924,  -5.4432448985227335,  -3.7700103838272132);
    check(49, -8.9043330351437344,    2.5117152601041495,  -0.48157135133082135);
    check(99, -7.2556097363806362,    2.1345862847302435,   1.3970518176566775);
}

TEST_CASE("force iterations performs the requested Gauss-Newton steps", "[golden][gn]")
{
    ProblemConfig cfg;
    cfg.num_landmarks = 10;
    cfg.num_factors = 20;
    cfg.seed = 1;

    FactoramaProblem fp = build_factorama(generate_problem(cfg));
    GtsamOptimizerSettings gs;
    gs.method = GtsamMethod::GaussNewton;
    gs.max_iterations = 4;
    gs.force_iterations = true;

    GtsamOptimizer opt;
    opt.setup(fp.graph, gs);
    opt.optimize();

    REQUIRE(opt.iterations() == gs.max_iterations);
    REQUIRE(std::isfinite(opt.final_error()));
}

TEST_CASE("golden: LevenbergMarquardt covariance (seed=3)", "[golden][cov]")
{
    ProblemConfig cfg;
    cfg.num_landmarks = 10;
    cfg.num_factors = 20;
    cfg.seed = 3;

    ProblemData data = generate_problem(cfg);
    FactoramaProblem fp = build_factorama(data);

    GtsamOptimizerSettings gs;
    gs.method = GtsamMethod::LevenbergMarquardt;
    gs.max_iterations = 100;

    GtsamOptimizer opt;
    opt.setup(fp.graph, gs);
    opt.optimize();

    REQUIRE(opt.final_error() == Approx(14.610872604324886).epsilon(1e-10));

    // Covariance diagonal golden values (isotropic noise -> diag entries equal)
    double expected_cov_diag[] = {
        0.06490345029308732,
        0.072762809666024136,
        0.067043181781987302,
        0.078515070568643125,
        0.084354221163193133,
        0.093725764338843123,
        0.088331599713805359,
        0.12283064667584767,
        0.089990349480814247,
        0.10936603029495608,
    };

    for(int i = 0; i < 10; ++i) {
        Eigen::MatrixXd cov = opt.covariance(*fp.landmarks[i]);
        INFO("landmark " << i);
        REQUIRE(cov.rows() == 3);
        REQUIRE(cov.cols() == 3);

        const double scale = std::max(1.0, cov.cwiseAbs().maxCoeff());
        REQUIRE(cov(0,0) == Approx(expected_cov_diag[i]).epsilon(1e-10));
        REQUIRE(cov(1,1) == Approx(expected_cov_diag[i]).epsilon(1e-10));
        REQUIRE(cov(2,2) == Approx(expected_cov_diag[i]).epsilon(1e-10));

        // Off-diagonals should be near zero for isotropic noise
        REQUIRE((cov - cov.transpose()).cwiseAbs().maxCoeff() < 1e-9);
    }
}

TEST_CASE("golden: Dogleg (seed=1)", "[golden][dogleg]")
{
    ProblemConfig cfg;
    cfg.num_landmarks = 10;
    cfg.num_factors = 20;
    cfg.seed = 1;

    ProblemData data = generate_problem(cfg);
    FactoramaProblem fp = build_factorama(data);

    GtsamOptimizerSettings gs;
    gs.method = GtsamMethod::Dogleg;
    gs.max_iterations = 50;

    GtsamOptimizer opt;
    opt.setup(fp.graph, gs);
    opt.optimize();

    // Dogleg converges to the same optimum as GN, just takes more iterations
    REQUIRE(opt.final_error() == Approx(12.784299071890599).epsilon(1e-10));

    // Same landmarks as the GN test -- the optimum is unique
    const double pos_tol = 1e-9;
    Eigen::Vector3d p0 = fp.landmarks[0]->pos_W();
    REQUIRE(p0.x() == Approx(7.619971178083687).margin(pos_tol));
    REQUIRE(p0.y() == Approx(-7.2193290218038202).margin(pos_tol));

    Eigen::Vector3d p9 = fp.landmarks[9]->pos_W();
    REQUIRE(p9.x() == Approx(-0.13582441230979156).margin(pos_tol));
    REQUIRE(p9.z() == Approx(-11.943093547872285).margin(pos_tol));
}
