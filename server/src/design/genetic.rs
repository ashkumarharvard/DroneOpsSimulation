//! Genetic algorithm over combinations of catalog parts.
//!
//! A genome picks one frame, motor, ESC, propeller and battery. Fitness is the design's cost,
//! plus a penalty for infeasible designs that shrinks as they get closer to feasible
//! (`search::fitness`). Each generation keeps the best few (elitism) and fills up with children of
//! tournament-selected parents (uniform crossover, then random mutation, then repair: a battery
//! or propeller the other parts cannot use is swapped for a random one they can). Every design is
//! evaluated once and cached. Several independent populations (islands) evolve in turn. When a
//! population stops improving, its best design is refined
//! by local search: single-part changes, then two-part changes (such as a higher-voltage battery
//! with motors rated for it), until none is fitter.

use super::airframe::prop_fits;
use super::bemt::PropTable;
use super::candidate::{AvionicsTotal, Candidate};
use super::search::{evaluate, fitness};
use crate::drone::{Catalog, DesignRow, Requirements};
use crate::planner::FlightSample;
use rand::rngs::StdRng;
use rand::seq::SliceRandom;
use rand::{Rng, SeedableRng};
use rayon::prelude::*;
use std::collections::HashMap;

/// Indexes of the frame, motor, ESC, propeller and battery.
pub type Genome = [usize; 5];

/// The parts a design can be built from.
#[derive(Clone, Copy)]
pub struct Space<'a> {
    pub catalog: &'a Catalog,
    /// BEMT tables, one per propeller.
    pub tables: &'a [PropTable],
    pub avionics: &'a AvionicsTotal,
    pub cargo_kg: f64,
}

impl<'a> Space<'a> {
    pub fn sizes(&self) -> Genome {
        let c = self.catalog;
        [
            c.frames.len(),
            c.motors.len(),
            c.escs.len(),
            c.propellers.len(),
            c.batteries.len(),
        ]
    }

    /// Number of possible combinations.
    pub fn size(&self) -> usize {
        self.sizes().iter().product()
    }

    pub fn candidate(&self, g: Genome) -> Candidate<'a> {
        let c = self.catalog;
        Candidate {
            frame: &c.frames[g[0]],
            motor: &c.motors[g[1]],
            esc: &c.escs[g[2]],
            prop: &c.propellers[g[3]],
            table: &self.tables[g[3]],
            battery: &c.batteries[g[4]],
            avionics: self.avionics,
            cargo_kg: self.cargo_kg,
        }
    }

    pub fn random(&self, rng: &mut StdRng) -> Genome {
        self.repair(self.sizes().map(|n| rng.gen_range(0..n)), rng)
    }

    /// Whether the battery's voltage suits the motor and ESC.
    pub fn battery_suits(&self, g: Genome) -> bool {
        let c = self.catalog;
        let (m, e, cells) = (&c.motors[g[1]], &c.escs[g[2]], c.batteries[g[4]].cells);
        (m.min_cells..=m.max_cells).contains(&cells) && (e.min_cells..=e.max_cells).contains(&cells)
    }

    /// Whether the propeller suits the motor and fits the frame.
    pub fn prop_suits(&self, g: Genome) -> bool {
        let c = self.catalog;
        let p = &c.propellers[g[3]];
        p.diameter_in <= c.motors[g[1]].max_prop_in && prop_fits(&c.frames[g[0]], p)
    }

    /// Replaces gene `i` with a random choice passing `ok`, if it fails it and any choice passes.
    fn redraw(&self, g: Genome, i: usize, ok: impl Fn(Genome) -> bool, rng: &mut StdRng) -> Genome {
        if ok(g) {
            return g;
        }
        let choices: Vec<Genome> = (0..self.sizes()[i])
            .map(|v| {
                let mut h = g;
                h[i] = v;
                h
            })
            .filter(|h| ok(*h))
            .collect();
        choices.choose(rng).copied().unwrap_or(g)
    }

    /// Swaps a battery or propeller the other parts cannot use for a random one they can.
    pub fn repair(&self, g: Genome, rng: &mut StdRng) -> Genome {
        let g = self.redraw(g, 4, |h| self.battery_suits(h), rng);
        self.redraw(g, 3, |h| self.prop_suits(h), rng)
    }
}

#[derive(Debug, Clone, Copy)]
pub struct Settings {
    pub population: usize,
    pub max_generations: usize,
    /// Stop after this many generations without a better design.
    pub patience: usize,
    pub tournament: usize,
    /// Chance that each gene of a child is replaced by a random part.
    pub mutation: f64,
    pub elite: usize,
    /// Independent populations evolved one after another (sharing evaluations), so one stuck
    /// in a poor region of the catalog does not decide the result.
    pub islands: usize,
    pub seed: u64,
}

pub const SETTINGS: Settings = Settings {
    population: 64,
    max_generations: 100,
    patience: 20,
    tournament: 3,
    mutation: 0.2,
    elite: 4,
    islands: 4,
    seed: 0x00D2_0E5E,
};

/// Evaluated designs, with their fitness.
pub struct Evaluator<'a> {
    space: Space<'a>,
    req: &'a Requirements,
    samples: &'a [FlightSample],
    seen: HashMap<Genome, (DesignRow, f64)>,
}

impl<'a> Evaluator<'a> {
    pub fn new(space: Space<'a>, req: &'a Requirements, samples: &'a [FlightSample]) -> Self {
        Evaluator {
            space,
            req,
            samples,
            seen: HashMap::new(),
        }
    }

    /// Evaluates, in parallel, the genomes not evaluated before.
    pub fn evaluate_all(&mut self, genomes: &[Genome]) {
        let mut new: Vec<Genome> = genomes
            .iter()
            .filter(|g| !self.seen.contains_key(*g))
            .copied()
            .collect();
        new.sort_unstable();
        new.dedup();
        let (space, req, samples) = (self.space, self.req, self.samples);
        let rows: Vec<(Genome, DesignRow)> = new
            .par_iter()
            .map(|g| (*g, evaluate(&space.candidate(*g), req, samples)))
            .collect();
        for (g, row) in rows {
            let f = fitness(&row, req);
            self.seen.insert(g, (row, f));
        }
    }

    /// Fitness of an evaluated genome (infinite if it was not evaluated).
    pub fn fitness(&self, g: &Genome) -> f64 {
        self.seen.get(g).map_or(f64::INFINITY, |(_, f)| *f)
    }

    pub fn into_rows(self) -> Vec<(Genome, DesignRow)> {
        self.seen
            .into_iter()
            .map(|(g, (row, _))| (g, row))
            .collect()
    }
}

/// Each gene from either parent.
pub fn crossover(a: Genome, b: Genome, rng: &mut StdRng) -> Genome {
    std::array::from_fn(|i| if rng.gen_bool(0.5) { a[i] } else { b[i] })
}

/// Each gene replaced by a random part with probability `rate`.
pub fn mutate(g: Genome, sizes: Genome, rate: f64, rng: &mut StdRng) -> Genome {
    std::array::from_fn(|i| {
        if rng.gen_bool(rate) {
            rng.gen_range(0..sizes[i])
        } else {
            g[i]
        }
    })
}

/// The fittest of `k` random members of the population.
pub fn tournament(
    pop: &[Genome],
    fit: impl Fn(&Genome) -> f64,
    k: usize,
    rng: &mut StdRng,
) -> Genome {
    (0..k)
        .map(|_| pop[rng.gen_range(0..pop.len())])
        .min_by(|a, b| fit(a).total_cmp(&fit(b)))
        .expect("tournament of at least one")
}

/// The population sorted fittest first.
fn ranked(pop: &[Genome], eval: &Evaluator) -> Vec<Genome> {
    let mut sorted = pop.to_vec();
    sorted.sort_by(|a, b| eval.fitness(a).total_cmp(&eval.fitness(b)));
    sorted
}

/// The next generation: the elite, then children of tournament-selected parents.
pub fn next_generation(
    pop: &[Genome],
    eval: &Evaluator,
    s: &Settings,
    sizes: Genome,
    rng: &mut StdRng,
) -> Vec<Genome> {
    let mut next: Vec<Genome> = ranked(pop, eval).into_iter().take(s.elite).collect();
    let fit = |g: &Genome| eval.fitness(g);
    while next.len() < s.population {
        let (a, b) = (
            tournament(pop, fit, s.tournament, rng),
            tournament(pop, fit, s.tournament, rng),
        );
        let child = mutate(crossover(a, b, rng), sizes, s.mutation, rng);
        next.push(eval.space.repair(child, rng));
    }
    next
}

/// Every design differing from `g` in exactly one part.
pub fn neighbors(g: Genome, sizes: Genome) -> Vec<Genome> {
    let mut all = Vec::new();
    for (i, &n) in sizes.iter().enumerate() {
        for v in (0..n).filter(|v| *v != g[i]) {
            let mut h = g;
            h[i] = v;
            all.push(h);
        }
    }
    all
}

/// Every design differing from `g` in exactly two parts.
pub fn pair_neighbors(g: Genome, sizes: Genome) -> Vec<Genome> {
    neighbors(g, sizes)
        .into_iter()
        .flat_map(|h| {
            let changed = (0..5).find(|&i| h[i] != g[i]).unwrap_or(0);
            neighbors(h, sizes)
                .into_iter()
                .filter(move |k| (changed + 1..5).any(|j| k[j] != h[j]))
        })
        .collect()
}

/// The fittest of `near`, if it is fitter than `g`.
fn fitter(eval: &mut Evaluator, g: Genome, near: Vec<Genome>) -> Option<Genome> {
    eval.evaluate_all(&near);
    near.into_iter()
        .min_by(|a, b| eval.fitness(a).total_cmp(&eval.fitness(b)))
        .filter(|b| eval.fitness(b) < eval.fitness(&g))
}

/// Local search from `g`: moves to the fittest single-part change, or failing that two-part
/// change, until neither is fitter.
pub fn refine(eval: &mut Evaluator, mut g: Genome, sizes: Genome) -> Genome {
    loop {
        let next = fitter(eval, g, neighbors(g, sizes))
            .or_else(|| fitter(eval, g, pair_neighbors(g, sizes)));
        match next {
            Some(b) => g = b,
            None => return g,
        }
    }
}

/// Evaluated designs and how many generations ran.
pub struct SearchResult {
    pub rows: Vec<(Genome, DesignRow)>,
    pub generations: usize,
}

/// Runs the genetic algorithm, then refines its best design.
pub fn search(
    space: Space,
    req: &Requirements,
    samples: &[FlightSample],
    s: &Settings,
) -> SearchResult {
    let sizes = space.sizes();
    let mut eval = Evaluator::new(space, req, samples);
    let mut generations = 0;
    for island in 0..s.islands {
        let (best, ran) = evolve(&mut eval, s, s.seed.wrapping_add(island as u64));
        generations += ran;
        refine(&mut eval, best, sizes);
    }
    SearchResult {
        rows: eval.into_rows(),
        generations,
    }
}

/// Evolves one population until it stops improving; returns its best design and how many
/// generations ran.
fn evolve(eval: &mut Evaluator, s: &Settings, seed: u64) -> (Genome, usize) {
    let mut rng = StdRng::seed_from_u64(seed);
    let (space, sizes) = (eval.space, eval.space.sizes());
    let mut pop: Vec<Genome> = (0..s.population).map(|_| space.random(&mut rng)).collect();
    eval.evaluate_all(&pop);
    let (mut best, mut since_better, mut generations) = (ranked(&pop, eval)[0], 0, 0);
    while generations < s.max_generations && since_better < s.patience {
        pop = next_generation(&pop, eval, s, sizes, &mut rng);
        eval.evaluate_all(&pop);
        generations += 1;
        let top = ranked(&pop, eval)[0];
        if eval.fitness(&top) < eval.fitness(&best) {
            (best, since_better) = (top, 0);
        } else {
            since_better += 1;
        }
    }
    (best, generations)
}

#[cfg(test)]
mod tests {
    use super::super::catalog;
    use super::super::mission::{requirements, tests::mission};
    use super::*;

    #[test]
    fn operators_stay_within_the_catalog() {
        let mut rng = StdRng::seed_from_u64(3);
        let sizes = [2, 3, 4, 5, 6];
        let (a, b) = ([0, 0, 0, 0, 0], [1, 2, 3, 4, 5]);
        for _ in 0..200 {
            let c = crossover(a, b, &mut rng);
            assert!((0..5).all(|i| c[i] == a[i] || c[i] == b[i]));
            let m = mutate(c, sizes, 0.5, &mut rng);
            assert!((0..5).all(|i| m[i] < sizes[i]));
        }
        assert_eq!(mutate(b, sizes, 0.0, &mut rng), b);
        assert_eq!(neighbors(a, sizes).len(), 1 + 2 + 3 + 4 + 5);
        let pairs = pair_neighbors(a, sizes);
        let expected: usize = (0..5)
            .flat_map(|i| (i + 1..5).map(move |j| (sizes[i] - 1) * (sizes[j] - 1)))
            .sum();
        assert_eq!(pairs.len(), expected);
        assert!(pairs
            .iter()
            .all(|p| (0..5).filter(|&i| p[i] != a[i]).count() == 2));
    }

    #[test]
    fn tournament_picks_the_fittest_entrant() {
        let mut rng = StdRng::seed_from_u64(4);
        let pop = [[0; 5], [1; 5], [2; 5]];
        let fit = |g: &Genome| g[0] as f64;
        assert_eq!(tournament(&pop, fit, 50, &mut rng), [0; 5]);
        assert!(pop.contains(&tournament(&pop, fit, 1, &mut rng)));
    }

    /// The cheapest feasible cost, trying every combination.
    fn brute_force(space: Space, req: &Requirements, samples: &[FlightSample]) -> Option<f64> {
        let sizes = space.sizes();
        let all: Vec<Genome> = (0..space.size())
            .map(|mut k| {
                std::array::from_fn(|i| {
                    let v = k % sizes[i];
                    k /= sizes[i];
                    v
                })
            })
            .collect();
        all.par_iter()
            .map(|g| evaluate(&space.candidate(*g), req, samples))
            .filter(|r| r.feasible)
            .map(|r| r.cost_usd)
            .min_by(f64::total_cmp)
    }

    #[test]
    fn finds_the_cheapest_design_that_brute_force_finds() {
        let dir = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("../catalog");
        let catalog = catalog::load(&dir).unwrap();
        let tables: Vec<PropTable> = catalog.propellers.iter().map(PropTable::new).collect();
        let avionics = AvionicsTotal::of(&catalog.avionics);
        let samples = mission();
        let req = requirements(&samples);
        for cargo_kg in [0.0, 1.5] {
            let space = Space {
                catalog: &catalog,
                tables: &tables,
                avionics: &avionics,
                cargo_kg,
            };
            let exact = brute_force(space, &req, &samples);
            assert!(exact.is_some());
            for seed in 0..6 {
                let settings = Settings { seed, ..SETTINGS };
                let result = search(space, &req, &samples, &settings);
                let ga = result
                    .rows
                    .iter()
                    .filter(|(_, r)| r.feasible)
                    .map(|(_, r)| r.cost_usd)
                    .min_by(f64::total_cmp);
                assert_eq!(ga, exact, "cargo {cargo_kg}, seed {seed}");
                let n = result.rows.len();
                assert!(n < space.size() / 5, "{n} evaluated");
            }
        }
    }
}
