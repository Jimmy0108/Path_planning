#include <xtensor/xrandom.hpp>
// Seed the xtensor default engine before the Nav2 MPPI plugin draws its batch.
// Tested by comparing same/different-seed command sequences at runtime.
void seed_noise(unsigned seed) {xt::random::seed(seed);}
