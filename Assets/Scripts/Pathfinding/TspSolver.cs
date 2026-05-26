using System;
using System.Collections.Generic;

namespace Pathfinding
{
    public static class TspSolver
    {
        public static List<NodePos> GetOptimalRoute(float[,] distanceMatrix, List<NodePos> nodePositions)
        {
            List<int> optimalRouteIndices = GetOptimalRoute(distanceMatrix);
            List<NodePos> optimalRoute = new List<NodePos>();
            foreach (int index in optimalRouteIndices)
            {
                optimalRoute.Add(nodePositions[index]);
            }
            return optimalRoute;
        }

        /// <summary>
        /// Solves for the shortest path starting at index 0, visiting all intermediate indices,
        /// and finishing at index [n-1].
        /// </summary>
        /// <param name="dist">The distance matrix built from your Dijkstra runs.</param>
        /// <returns>A list of indices in the optimal order.</returns>
        public static List<int> GetOptimalRoute(float[,] dist)
        {
            int n = dist.GetLength(0);
            // We only "visit" the start and intermediate nodes in the mask.
            // The end node (n-1) is handled as a final transition.
            int intermediateCount = n - 1;
            float[,] memo = new float[intermediateCount, 1 << intermediateCount];
            int[,] parent = new int[intermediateCount, 1 << intermediateCount];

            // Initialize memo table with -1
            for (int i = 0; i < intermediateCount; i++)
                for (int j = 0; j < (1 << intermediateCount); j++)
                    memo[i, j] = -1;

            // Start recursion: Start at index 0, mask has only bit 0 set
            Solve(0, 1, intermediateCount, dist, memo, parent);

            // Reconstruct the path
            return ReconstructPath(n, parent);
        }


        private static float Solve(int curr, int mask, int intermediateCount, float[,] dist, float[,] memo, int[,] parent)
        {
            // Base Case: All intermediate nodes (including start) have been visited
            if (mask == (1 << intermediateCount) - 1)
            {
                // Return the distance from the current node to the fixed "End" node (n-1)
                return dist[curr, intermediateCount];
            }

            if (memo[curr, mask] != -1) return memo[curr, mask];

            float bestDist = float.MaxValue;
            int bestNext = -1;

            for (int next = 0; next < intermediateCount; next++)
            {
                if ((mask & (1 << next)) == 0) // If not visited
                {
                    float currentDist = dist[curr, next] + Solve(next, mask | (1 << next), intermediateCount, dist, memo, parent);
                    if (currentDist < bestDist)
                    {
                        bestDist = currentDist;
                        bestNext = next;
                    }
                }
            }

            parent[curr, mask] = bestNext;
            return memo[curr, mask] = bestDist;
        }

        private static List<int> ReconstructPath(int n, int[,] parent)
        {
            List<int> path = new List<int>();
            int curr = 0;
            int mask = 1;
            int intermediateCount = n - 1;

            path.Add(0); // Start node

            while (mask != (1 << intermediateCount) - 1)
            {
                curr = parent[curr, mask];
                path.Add(curr);
                mask |= (1 << curr);
            }

            path.Add(n - 1); // Final End node
            return path;
        }
    }
}
