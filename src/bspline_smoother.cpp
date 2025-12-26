#include "bspline_smoother.h"
#include <iostream>
#include <fstream>
#include <algorithm>
#include <cmath>
#include <filesystem>
#include <limits>

namespace vpk {

BSplineSmoother::BSplineSmoother() {}

std::vector<Point> BSplineSmoother::smooth(const std::vector<Point>& points, 
                                          double smoothing_factor, 
                                          int num_points) {
    if (points.size() < 4) {
        std::cerr << "Warning: Not enough points for cubic B-spline (minimum 4). Returning original points." << std::endl;
        return points;
    }
    
    // Вычисляем контрольные точки
    auto control_points = computeControlPoints(points, smoothing_factor);
    
    // Степень сплайна (кубический = 3)
    const int p = 3;
    int n = control_points.size() - 1;
    
    // Генерируем вектор узлов
    auto knots = generateKnots(n, p);
    
    // Результирующие точки
    std::vector<Point> smoothed_points;
    smoothed_points.reserve(num_points);
    
    // Вычисляем сглаженную кривую
    for (int j = 0; j < num_points; ++j) {
        double u = knots[p] + (knots[n+1] - knots[p]) * j / (num_points - 1.0);
        
        // Ограничиваем u строго внутри допустимого диапазона
        u = std::max(knots[p], std::min(u, knots[n+1] - 1e-10));
        
        Point p_result = {0.0, 0.0};
        
        // Вычисляем сумму базисных функций
        for (int i = 0; i <= n; ++i) {
            double basis = basisFunction(i, p, u, knots);
            p_result.x += control_points[i].x * basis;
            p_result.y += control_points[i].y * basis;
        }
        
        smoothed_points.push_back(p_result);
    }
    
    // Исправление: принудительно устанавливаем первую и последнюю точки
    // равными исходным, чтобы сохранить граничные условия
    if (!smoothed_points.empty()) {
        // Первая точка должна соответствовать первой исходной
        smoothed_points.front() = control_points.front();
        
        // Последняя точка должна соответствовать последней исходной
        smoothed_points.back() = control_points.back();
    }
    
    return smoothed_points;
}

void BSplineSmoother::processAllFiles(const std::string& input_folder,
                                     const std::string& output_folder,
                                     double smoothing_factor) {
    
    // Создаем выходную папку если ее нет
    std::filesystem::create_directory(output_folder);
    
    // Маппинг входных файлов к выходным
    std::vector<std::pair<std::string, std::string>> file_pairs = {
        {"result_epsilon_5.txt", "SplB_epsilon_5.txt"},
        {"result_epsilon_10.txt", "SplB_epsilon_10.txt"},
        {"result_epsilon_20.txt", "SplB_epsilon_20.txt"},
        {"result_epsilon_30.txt", "SplB_epsilon_30.txt"},
        {"result_epsilon_50.txt", "SplB_epsilon_50.txt"}
    };
    
    std::cout << "\n=== B-Spline Smoothing Module ===" << std::endl;
    std::cout << "Input folder: " << input_folder << std::endl;
    std::cout << "Output folder: " << output_folder << std::endl;
    std::cout << "Smoothing factor: " << smoothing_factor << std::endl;
    std::cout << "Processing files..." << std::endl;
    
    for (const auto& pair : file_pairs) {
        std::string input_path = input_folder + "/" + pair.first;
        std::string output_path = output_folder + "/" + pair.second;
        
        // Проверяем существует ли входной файл
        if (!std::filesystem::exists(input_path)) {
            std::cout << "  Warning: Input file not found: " << input_path << std::endl;
            continue;
        }
        
        // Загружаем точки
        auto points = TrajectoryIO::loadFromFile(input_path);
        
        if (points.empty()) {
            std::cout << "  Warning: Empty or invalid file: " << input_path << std::endl;
            continue;
        }
        
        std::cout << "  Processing " << pair.first << " (" << points.size() << " points)..." << std::endl;
        
        // Сглаживаем траекторию
        auto smoothed_points = smooth(points, smoothing_factor, 200);
        
        // Сохраняем результат
        TrajectoryIO::saveToFile(smoothed_points, output_path);
        
        std::cout << "    -> Saved to " << pair.second << " (" << smoothed_points.size() << " points)" << std::endl;
        
        // Выводим статистику
        std::cout << "    Original points: " << points.size() 
                  << ", Smoothed points: " << smoothed_points.size() << std::endl;
        
        // Проверяем первую и последнюю точки
        if (!smoothed_points.empty()) {
            Point first_original = points.front();
            Point first_smoothed = smoothed_points.front();
            Point last_original = points.back();
            Point last_smoothed = smoothed_points.back();
            
            std::cout << "    Boundary points check:" << std::endl;
            std::cout << "      First point - Original: (" << first_original.x << ", " << first_original.y 
                      << "), Smoothed: (" << first_smoothed.x << ", " << first_smoothed.y << ")" << std::endl;
            std::cout << "      Last point - Original: (" << last_original.x << ", " << last_original.y 
                      << "), Smoothed: (" << last_smoothed.x << ", " << last_smoothed.y << ")" << std::endl;
            
            // Вычисляем ошибки для граничных точек
            double first_error = std::sqrt(std::pow(first_original.x - first_smoothed.x, 2) + 
                                          std::pow(first_original.y - first_smoothed.y, 2));
            double last_error = std::sqrt(std::pow(last_original.x - last_smoothed.x, 2) + 
                                         std::pow(last_original.y - last_smoothed.y, 2));
            
            std::cout << "      Boundary errors - First: " << first_error << ", Last: " << last_error << std::endl;
        }
        
        // Вычисляем и выводим ошибку аппроксимации
        if (!smoothed_points.empty()) {
            double max_error = 0.0;
            double avg_error = 0.0;
            int count = 0;
            
            // Для каждой исходной точки находим ближайшую сглаженную
            for (const auto& orig : points) {
                double min_dist = std::numeric_limits<double>::max();
                for (const auto& smoothed : smoothed_points) {
                    double dx = orig.x - smoothed.x;
                    double dy = orig.y - smoothed.y;
                    double dist = std::sqrt(dx*dx + dy*dy);
                    min_dist = std::min(min_dist, dist);
                }
                max_error = std::max(max_error, min_dist);
                avg_error += min_dist;
                count++;
            }
            avg_error /= count;
            
            std::cout << "    Approximation error: max = " << max_error 
                      << ", avg = " << avg_error << std::endl;
        }
    }
    
    std::cout << "\n=== Smoothing completed! ===" << std::endl;
    std::cout << "Files created in " << output_folder << ":" << std::endl;
    for (const auto& pair : file_pairs) {
        std::string output_path = output_folder + "/" + pair.second;
        if (std::filesystem::exists(output_path)) {
            auto smoothed_points = TrajectoryIO::loadFromFile(output_path);
            std::cout << "  • " << pair.second << " (" << smoothed_points.size() << " points)" << std::endl;
        }
    }
}

double BSplineSmoother::basisFunction(int i, int p, double u, const std::vector<double>& knots) {
    if (p == 0) {
        return (knots[i] <= u && u < knots[i+1]) ? 1.0 : 0.0;
    }
    
    double denom1 = knots[i+p] - knots[i];
    double denom2 = knots[i+p+1] - knots[i+1];
    
    double term1 = 0.0;
    double term2 = 0.0;
    
    if (denom1 != 0.0) {
        term1 = ((u - knots[i]) / denom1) * basisFunction(i, p-1, u, knots);
    }
    
    if (denom2 != 0.0) {
        term2 = ((knots[i+p+1] - u) / denom2) * basisFunction(i+1, p-1, u, knots);
    }
    
    return term1 + term2;
}

std::vector<double> BSplineSmoother::generateKnots(int n, int p) {
    std::vector<double> knots(n + p + 2);
    
    // Первые p+1 узлов = 0
    for (int i = 0; i <= p; ++i) {
        knots[i] = 0.0;
    }
    
    // Внутренние узлы равномерно распределены
    for (int i = p+1; i <= n; ++i) {
        knots[i] = (i - p) / static_cast<double>(n - p + 1);
    }
    
    // Последние p+1 узлов = 1
    for (int i = n+1; i <= n+p+1; ++i) {
        knots[i] = 1.0;
    }
    
    return knots;
}

double BSplineSmoother::chordLengthParameterization(const std::vector<Point>& points, int index) {
    if (index == 0) return 0.0;
    if (index == points.size() - 1) return 1.0;
    
    double total_length = 0.0;
    for (size_t i = 1; i < points.size(); ++i) {
        double dx = points[i].x - points[i-1].x;
        double dy = points[i].y - points[i-1].y;
        total_length += std::sqrt(dx*dx + dy*dy);
    }
    
    double cumulative_length = 0.0;
    for (int i = 1; i <= index; ++i) {
        double dx = points[i].x - points[i-1].x;
        double dy = points[i].y - points[i-1].y;
        cumulative_length += std::sqrt(dx*dx + dy*dy);
    }
    
    return cumulative_length / total_length;
}

std::vector<Point> BSplineSmoother::computeControlPoints(const std::vector<Point>& points, 
                                                       double smoothing_factor) {
    // Для простоты используем исходные точки как контрольные,
    // но с возможностью сдвига в зависимости от фактора сглаживания
    std::vector<Point> control_points = points;
    
    // Если smoothing_factor > 0, слегка сдвигаем контрольные точки
    // для создания более гладкой кривой
    if (smoothing_factor > 0 && points.size() >= 3) {
        for (size_t i = 1; i < points.size() - 1; ++i) {
            // Вычисляем среднюю точку между соседями
            double avg_x = (points[i-1].x + points[i+1].x) / 2.0;
            double avg_y = (points[i-1].y + points[i+1].y) / 2.0;
            
            // Интерполируем между исходной точкой и средней
            control_points[i].x = points[i].x * (1.0 - smoothing_factor) + 
                                  avg_x * smoothing_factor;
            control_points[i].y = points[i].y * (1.0 - smoothing_factor) + 
                                  avg_y * smoothing_factor;
        }
    }
    
    // Гарантируем, что первая и последняя контрольные точки точно соответствуют исходным
    // Это важно для сохранения граничных условий
    if (!control_points.empty()) {
        control_points.front() = points.front();
        control_points.back() = points.back();
    }
    
    return control_points;
}

} // namespace vpk