using System.Collections.Generic;

namespace OpenIK
{
    public partial class LegGrounder
    {
        // The leg solvers that only Step runs. Kept here because an Inspector edit of the Legs list replaces
        // every Leg.
        private readonly List<ClaimedSolver> _claimedSolvers = new();

        // Claim the solvers of all legs, and give back those that are no longer listed.
        private void ClaimSolvers()
        {
            for (int i = _claimedSolvers.Count - 1; i >= 0; i--)
            {
                ClaimedSolver claimed = _claimedSolvers[i];
                bool isListed = legs.Exists(leg => leg.solver == claimed.Solver);
                if (!isListed)
                {
                    claimed.RestoreSettings();
                    _claimedSolvers.RemoveAt(i);
                }
            }
            foreach (Leg leg in legs)
            {
                bool isClaimed = _claimedSolvers.Exists(claimed => claimed.Solver == leg.solver);
                if (!isClaimed)
                {
                    _claimedSolvers.Add(new ClaimedSolver(leg.solver));
                }
            }
            TakeOverSolvers();
        }

        // Let only Step run the claimed solvers, also while the grounder is disabled. On its own, a solver
        // would hold its foot at the last Target.
        private void TakeOverSolvers()
        {
            foreach (ClaimedSolver claimed in _claimedSolvers)
            {
                if (claimed.Solver != null)
                {
                    claimed.Solver.UpdateMode = OpenIK.UpdateMode.Manual;
                    claimed.Solver.ApplyMode = ApplyMode.Automatic;
                    claimed.Solver.SolveFromReferencePose = false;
                }
            }
        }

        private void ReleaseSolvers()
        {
            foreach (ClaimedSolver claimed in _claimedSolvers)
            {
                claimed.RestoreSettings();
            }
            _claimedSolvers.Clear();
        }

        // A leg solver with the settings it had before the grounder claimed it.
        private sealed class ClaimedSolver
        {
            public readonly SingleChainSolverBase Solver;
            private readonly UpdateMode _updateMode;
            private readonly ApplyMode _applyMode;
            private readonly bool _solveFromReferencePose;

            public ClaimedSolver(SingleChainSolverBase solver)
            {
                Solver = solver;
                _updateMode = solver.UpdateMode;
                _applyMode = solver.ApplyMode;
                _solveFromReferencePose = solver.SolveFromReferencePose;
            }

            public void RestoreSettings()
            {
                if (Solver == null)
                {
                    return;
                }
                Solver.UpdateMode = _updateMode;
                Solver.ApplyMode = _applyMode;
                Solver.SolveFromReferencePose = _solveFromReferencePose;
            }
        }
    }
}
