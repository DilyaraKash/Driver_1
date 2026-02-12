using System;
using System.Collections.Generic;
using System.Linq;

namespace DriverMatchingV2
{
    public struct Point
    {
        public int DriverId, X, Y;

        public Point(int driverId, int x, int y)
        {
            DriverId = driverId;
            X = x;
            Y = y;
        }
    }

    public class OrderRequest
    {
        public int X, Y, TopK;

        public OrderRequest(int x, int y, int topK)
        {
            X = x;
            Y = y;
            TopK = topK;
        }
    }

    public class SpatialGridMatcher
    {
        private readonly Dictionary<int, List<Point>> grid;
        private readonly int cellSize;
        private readonly int gridWidth, gridHeight;

        public SpatialGridMatcher(List<Point> drivers, int mapWidth = 100, int mapHeight = 100, int gridSize = 5)
        {
            cellSize = gridSize;
            gridWidth = (mapWidth + cellSize - 1) / cellSize;
            gridHeight = (mapHeight + cellSize - 1) / cellSize;
            grid = new Dictionary<int, List<Point>>();

            foreach (var driver in drivers)
            {
                int cellX = driver.X / cellSize;
                int cellY = driver.Y / cellSize;
                int cellKey = cellX * gridHeight + cellY;

                if (!grid.ContainsKey(cellKey))
                    grid[cellKey] = new List<Point>();
                grid[cellKey].Add(driver);
            }
        }

        public List<Point> FindNearest(OrderRequest order, int maxDistance = 50)
        {
            var candidates = new List<(int dist, Point point)>();

            int centerX = order.X / cellSize;
            int centerY = order.Y / cellSize;

            for (int dx = -2; dx <= 2; dx++)
            {
                for (int dy = -2; dy <= 2; dy++)
                {
                    int cellX = centerX + dx;
                    int cellY = centerY + dy;

                    if (cellX < 0 || cellX >= gridWidth || cellY < 0 || cellY >= gridHeight)
                        continue;

                    int cellKey = cellX * gridHeight + cellY;
                    if (grid.ContainsKey(cellKey))
                    {
                        foreach (var driver in grid[cellKey])
                        {
                            int dist = DistanceSq(order.X, order.Y, driver.X, driver.Y);
                            if (dist <= maxDistance * maxDistance)
                                candidates.Add((dist, driver));
                        }
                    }
                }
            }

            candidates.Sort((a, b) =>
            {
                int distCmp = a.dist.CompareTo(b.dist);
                return distCmp != 0 ? distCmp : a.point.DriverId.CompareTo(b.point.DriverId);
            });

            return candidates.Take(order.TopK).Select(x => x.point).ToList();
        }

        private int DistanceSq(int x1, int y1, int x2, int y2)
        {
            int dx = x1 - x2;
            int dy = y1 - y2;
            return dx * dx + dy * dy;
        }
    }

    class Program
    {
        static void Main()
        {
            var drivers = new List<Point>
            {
                new Point(1, 0, 0), new Point(2, 5, 5), new Point(3, 2, 1),
                new Point(4, 10, 10), new Point(5, 3, 3), new Point(6, 1, 2),
                new Point(7, 8, 1), new Point(8, 2, 1)
            };

            var matcher = new SpatialGridMatcher(drivers);
            var order = new OrderRequest(2, 2, 5);

            var nearest = matcher.FindNearest(order);

            Console.WriteLine("Nearest drivers (sorted by distance, then ID):");
            foreach (var driver in nearest)
            {
                Console.WriteLine($"ID={driver.DriverId}, Pos=({driver.X},{driver.Y})");
            }

            Console.ReadKey();
        }
    }
}
