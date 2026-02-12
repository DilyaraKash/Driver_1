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

    public class QuadTreeMatcher
    {
        private readonly QuadTreeNode root;

        public QuadTreeMatcher(List<Point> drivers, int mapWidth = 100, int mapHeight = 100)
        {
            root = BuildQuadTree(drivers, 0, 0, mapWidth, mapHeight, 4);
        }

        public List<Point> FindNearest(OrderRequest order)
        {
            var candidates = new List<(int dist, Point point)>();
            SearchNearest(root, order, candidates, order.TopK);

            candidates.Sort((a, b) =>
            {
                int distCmp = a.dist.CompareTo(b.dist);
                return distCmp != 0 ? distCmp : a.point.DriverId.CompareTo(b.point.DriverId);
            });

            return candidates.Take(order.TopK).Select(x => x.point).ToList();
        }

        private void SearchNearest(QuadTreeNode node, OrderRequest order, List<(int dist, Point point)> candidates, int k)
        {
            if (node == null) return;

            foreach (var point in node.Points)
            {
                int dist = DistanceSq(order.X, order.Y, point.X, point.Y);
                if (candidates.Count < k || dist < candidates.Max(c => c.dist))
                {
                    candidates.Add((dist, point));
                    if (candidates.Count > k)
                        candidates.Remove(candidates.Max());
                }
            }

            var children = new[] { node.NW, node.NE, node.SW, node.SE }
                .Where(n => n != null)
                .OrderBy(n => DistanceToRect(order.X, order.Y, n.Bounds));

            foreach (var child in children)
                SearchNearest(child, order, candidates, k);
        }

        private QuadTreeNode BuildQuadTree(List<Point> drivers, int x, int y, int width, int height, int capacity)
        {
            var node = new QuadTreeNode
            {
                Bounds = new Rect { X = x, Y = y, Width = width, Height = height }
            };

            foreach (var driver in drivers)
            {
                if (Contains(node.Bounds, driver))
                {
                    node.Points.Add(driver);
                }
            }

            if (node.Points.Count <= capacity || width < 4 || height < 4)
                return node;

            int midX = x + width / 2;
            int midY = y + height / 2;

            node.NW = BuildQuadTree(drivers, x, midY, midX - x, height - midY, capacity);
            node.NE = BuildQuadTree(drivers, midX, midY, x + width - midX, height - midY, capacity);
            node.SW = BuildQuadTree(drivers, x, y, midX - x, midY - y, capacity);
            node.SE = BuildQuadTree(drivers, midX, y, x + width - midX, midY - y, capacity);

            node.Points.Clear();
            return node;
        }

        private static bool Contains(Rect rect, Point point)
        {
            return point.X >= rect.X && point.X < rect.X + rect.Width &&
                   point.Y >= rect.Y && point.Y < rect.Y + rect.Height;
        }

        private static int DistanceToRect(int px, int py, Rect rect)
        {
            int dx = Math.Max(rect.X - px, Math.Max(0, px - (rect.X + rect.Width)));
            int dy = Math.Max(rect.Y - py, Math.Max(0, py - (rect.Y + rect.Height)));
            return dx * dx + dy * dy;
        }

        private static int DistanceSq(int x1, int y1, int x2, int y2)
        {
            int dx = x1 - x2;
            int dy = y1 - y2;
            return dx * dx + dy * dy;
        }
    }

    public struct Rect
    {
        public int X, Y, Width, Height;
    }

    public class QuadTreeNode
    {
        public Rect Bounds;
        public List<Point> Points = new List<Point>();
        public QuadTreeNode NW, NE, SW, SE;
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

            var order = new OrderRequest(2, 2, 5);

            Console.WriteLine("=== Spatial Grid ===");
            var gridMatcher = new SpatialGridMatcher(drivers);
            var gridResult = gridMatcher.FindNearest(order);
            foreach (var driver in gridResult)
                Console.WriteLine($"ID={driver.DriverId}, Pos=({driver.X},{driver.Y})");

            Console.WriteLine("\n=== QuadTree ===");
            var quadMatcher = new QuadTreeMatcher(drivers);
            var quadResult = quadMatcher.FindNearest(order);
            foreach (var driver in quadResult)
                Console.WriteLine($"ID={driver.DriverId}, Pos=({driver.X},{driver.Y})");

            Console.ReadKey();
        }
    }
}
