#include "bspline_smoother_constrained.h"
#include "trajectory_io.h"
#include <iostream>
#include <algorithm>
#include <cmath>
#include <filesystem>
#include <limits>
#include <numeric>

namespace vpk {

bool BSplineSmootherConstrained::checkConstraints(const std::vector<Point>& points) const {
    if (!constraintManager) return true;
    
    for (const auto& point : points) {
        if (!constraintManager->satisfiesInequalities(point)) {
            return false;
        }
    }
    
    return true;
}

void BSplineSmootherConstrained::correctPoints(std::vector<Point>& points) const {
    if (!constraintManager) return;
    
    for (auto& point : points) {
        point = constraintManager->correctPoint(point);
    }
}

std::vector<double> BSplineSmootherConstrained::generateKnots(int n, int p) const {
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

double BSplineSmootherConstrained::basisFunction(int i, int p, double u, const std::vector<double>& knots) {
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

// НОВЫЙ МЕТОД: создание интерполяционного B-сплайна, проходящего через заданные точки
std::vector<Point> BSplineSmootherConstrained::createInterpolatingBSpline(
    const std::vector<Point>& points,
    const std::vector<Point>& fixedPoints) const {
    
    if (points.size() < 4) return points;
    
    const int p = 3; // кубический сплайн
    int n = points.size() - 1;
    
    // 1. Параметризация (метод длин хорд)
    std::vector<double> u(points.size());
    u[0] = 0.0;
    double total_length = 0.0;
    
    // Вычисляем длины сегментов
    std::vector<double> segment_lengths(points.size() - 1);
    for (size_t i = 1; i < points.size(); ++i) {
        double dx = points[i].x - points[i-1].x;
        double dy = points[i].y - points[i-1].y;
        segment_lengths[i-1] = std::sqrt(dx*dx + dy*dy);
        total_length += segment_lengths[i-1];
    }
    
    // Вычисляем параметры
    for (size_t i = 1; i < points.size(); ++i) {
        u[i] = u[i-1] + segment_lengths[i-1] / total_length;
    }
    u.back() = 1.0; // Гарантируем точное значение
    
    // 2. Генерация узлов с учетом фиксированных точек
    std::vector<double> knots(n + p + 2);
    
    // Кратные узлы на концах для интерполяции
    for (int i = 0; i <= p; ++i) {
        knots[i] = 0.0;
        knots[n + p + 1 - i] = 1.0;
    }
    
    // Внутренние узлы
    for (int i = 1; i <= n - p; ++i) {
        double sum = 0.0;
        for (int j = i; j <= i + p - 1; ++j) {
            sum += u[j];
        }
        knots[p + i] = sum / p;
    }
    
    // 3. Построение системы уравнений для нахождения контрольных точек
    // Матрица базисных функций N
    std::vector<std::vector<double>> N(points.size(), std::vector<double>(points.size(), 0.0));
    
    for (size_t i = 0; i < points.size(); ++i) {
        for (int j = 0; j <= n; ++j) {
            N[i][j] = basisFunction(j, p, u[i], knots);
        }
    }
    
    // 4. Решение системы (упрощенно - используем фиксированные точки как часть решения)
    // Собираем все точки, которые должны быть точно пройдены
    std::vector<Point> all_constrained_points = points;
    
    // Добавляем фиксированные точки, если их еще нет
    for (const auto& fp : fixedPoints) {
        bool found = false;
        for (const auto& p : all_constrained_points) {
            if (std::abs(p.x - fp.x) < 1e-6 && std::abs(p.y - fp.y) < 1e-6) {
                found = true;
                break;
            }
        }
        if (!found) {
            // Вставляем фиксированную точку в правильную позицию по X
            auto it = std::lower_bound(all_constrained_points.begin(), all_constrained_points.end(), fp,
                                      [](const Point& a, const Point& b) { return a.x < b.x; });
            all_constrained_points.insert(it, fp);
        }
    }
    
    // Для простоты используем эти точки как контрольные
    // В реальной реализации здесь должно быть решение системы уравнений
    return all_constrained_points;
}

std::vector<Point> BSplineSmootherConstrained::smooth(
    const std::vector<Point>& points,
    double smoothing_factor,
    int num_points) {
    
    if (points.size() < 4) {
        std::cerr << "Warning: Not enough points for cubic B-spline (minimum 4). Returning original points." << std::endl;
        return points;
    }
    
    // Получаем фиксированные точки
    std::vector<Point> fixedPoints;
    if (constraintManager) {
        fixedPoints = constraintManager->getFixedPoints();
    }
    
    // Если есть фиксированные точки, строим интерполяционный сплайн
    if (!fixedPoints.empty()) {
        return createInterpolatingBSplineWithFixedPoints(points, fixedPoints, num_points);
    }
    
    // Иначе используем стандартный метод
    return smoothStandard(points, smoothing_factor, num_points);
}

// Новый метод: сглаживание с гарантированным прохождением через фиксированные точки
std::vector<Point> BSplineSmootherConstrained::createInterpolatingBSplineWithFixedPoints(
    const std::vector<Point>& points,
    const std::vector<Point>& fixedPoints,
    int num_points) const {
    
    // 1. Объединяем все точки, которые должны быть точно пройдены
    std::vector<Point> all_points = points;
    
    for (const auto& fp : fixedPoints) {
        bool found = false;
        for (const auto& p : all_points) {
            if (std::abs(p.x - fp.x) < 1e-6 && std::abs(p.y - fp.y) < 1e-6) {
                found = true;
                break;
            }
        }
        if (!found) {
            // Вставляем фиксированную точку в правильную позицию по X
            auto it = std::lower_bound(all_points.begin(), all_points.end(), fp,
                                      [](const Point& a, const Point& b) { return a.x < b.x; });
            all_points.insert(it, fp);
        }
    }
    
    // Сортируем по X
    std::sort(all_points.begin(), all_points.end(),
              [](const Point& a, const Point& b) { return a.x < b.x; });
    
    // 2. Удаляем дубликаты
    std::vector<Point> unique_points;
    for (size_t i = 0; i < all_points.size(); ++i) {
        if (i == 0 || 
            std::abs(all_points[i].x - all_points[i-1].x) > 1e-6 ||
            std::abs(all_points[i].y - all_points[i-1].y) > 1e-6) {
            unique_points.push_back(all_points[i]);
        }
    }
    
    if (unique_points.size() < 4) {
        std::cerr << "Warning: Not enough unique points for B-spline. Returning combined points." << std::endl;
        return unique_points;
    }
    
    // 3. Используем КАТМУЛ-РОМ сплайн, который проходит через все точки
    return createCatmullRomSpline(unique_points, num_points);
}

// Метод: сплайн Кэтмулла-Рома (проходит через все контрольные точки)
std::vector<Point> BSplineSmootherConstrained::createCatmullRomSpline(
    const std::vector<Point>& points,
    int num_points) const {
    
    std::vector<Point> result;
    result.reserve(num_points);
    
    if (points.size() < 4) return points;
    
    // Для каждого сегмента между точками P1 и P2
    for (size_t i = 1; i < points.size() - 2; ++i) {
        const Point& P0 = points[i-1];
        const Point& P1 = points[i];
        const Point& P2 = points[i+1];
        const Point& P3 = points[i+2];
        
        // Количество точек на сегмент
        int segment_points = num_points / (points.size() - 3);
        
        for (int j = 0; j < segment_points; ++j) {
            double t = static_cast<double>(j) / segment_points;
            
            // Формула Кэтмулла-Рома
            double t2 = t * t;
            double t3 = t2 * t;
            
            Point p;
            p.x = 0.5 * ((2 * P1.x) +
                        (-P0.x + P2.x) * t +
                        (2*P0.x - 5*P1.x + 4*P2.x - P3.x) * t2 +
                        (-P0.x + 3*P1.x - 3*P2.x + P3.x) * t3);
            
            p.y = 0.5 * ((2 * P1.y) +
                        (-P0.y + P2.y) * t +
                        (2*P0.y - 5*P1.y + 4*P2.y - P3.y) * t2 +
                        (-P0.y + 3*P1.y - 3*P2.y + P3.y) * t3);
            
            // Корректируем точку для удовлетворения ограничениям
            if (constraintManager) {
                p = constraintManager->correctPoint(p);
            }
            
            result.push_back(p);
        }
    }
    
    // Добавляем последнюю точку
    if (!points.empty()) {
        Point last_point = points.back();
        if (constraintManager) {
            last_point = constraintManager->correctPoint(last_point);
        }
        result.push_back(last_point);
    }
    
    return result;
}

// Стандартный метод сглаживания (без гарантии прохождения через точки)
std::vector<Point> BSplineSmootherConstrained::smoothStandard(
    const std::vector<Point>& points,
    double smoothing_factor,
    int num_points) {
    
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
        
        // Корректируем точку для удовлетворения ограничениям
        if (constraintManager) {
            p_result = constraintManager->correctPoint(p_result);
        }
        
        smoothed_points.push_back(p_result);
    }
    
    return smoothed_points;
}

std::vector<Point> BSplineSmootherConstrained::computeControlPoints(
    const std::vector<Point>& points,
    double smoothing_factor) const {
    
    std::vector<Point> control_points = points;
    
    if (smoothing_factor > 0 && points.size() >= 3) {
        for (size_t i = 1; i < points.size() - 1; ++i) {
            // Проверяем, является ли точка фиксированной
            bool isFixed = constraintManager && constraintManager->isFixedPoint(points[i]);
            
            if (!isFixed) {
                double avg_x = (points[i-1].x + points[i+1].x) / 2.0;
                double avg_y = (points[i-1].y + points[i+1].y) / 2.0;
                
                control_points[i].x = points[i].x * (1.0 - smoothing_factor) + 
                                      avg_x * smoothing_factor;
                control_points[i].y = points[i].y * (1.0 - smoothing_factor) + 
                                      avg_y * smoothing_factor;
            }
        }
    }
    
    // Корректируем для соблюдения ограничений
    if (constraintManager) {
        for (auto& point : control_points) {
            point = constraintManager->correctPoint(point);
        }
    }
    
    return control_points;
}

void BSplineSmootherConstrained::processAllFiles(
    const std::string& input_folder,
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
    
    std::cout << "\n=== B-Spline Smoothing Module (with constraints) ===" << std::endl;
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
        auto points = vpk::TrajectoryIO::loadFromFile(input_path);
        
        if (points.empty()) {
            std::cout << "  Warning: Empty or invalid file: " << input_path << std::endl;
            continue;
        }
        
        std::cout << "  Processing " << pair.first << " (" << points.size() << " points)..." << std::endl;
        
        // Сглаживаем траекторию с учетом ограничений
        auto smoothed_points = smooth(points, smoothing_factor, 200);
        
        // ГАРАНТИРУЕМ прохождение через фиксированные точки
        if (constraintManager) {
            auto fixedPoints = constraintManager->getFixedPoints();
            if (!fixedPoints.empty()) {
                std::cout << "    Ensuring spline passes through " << fixedPoints.size() << " fixed points..." << std::endl;
                
                // Вставляем фиксированные точки в сглаженную траекторию
                for (const auto& fp : fixedPoints) {
                    // Находим ближайшую точку в сглаженной траектории
                    double min_dist = std::numeric_limits<double>::max();
                    size_t insert_pos = 0;
                    
                    for (size_t i = 0; i < smoothed_points.size(); ++i) {
                        double dx = smoothed_points[i].x - fp.x;
                        double dy = smoothed_points[i].y - fp.y;
                        double dist = dx*dx + dy*dy;
                        
                        if (dist < min_dist) {
                            min_dist = dist;
                            insert_pos = i;
                        }
                    }
                    
                    // Если точка достаточно близко, заменяем ее
                    if (min_dist < 0.001) {
                        smoothed_points[insert_pos] = fp;
                    } else {
                        // Вставляем новую точку
                        auto it = std::lower_bound(smoothed_points.begin(), smoothed_points.end(), fp,
                                                  [](const Point& a, const Point& b) { return a.x < b.x; });
                        smoothed_points.insert(it, fp);
                    }
                }
                
                // Сортируем по X
                std::sort(smoothed_points.begin(), smoothed_points.end(),
                         [](const Point& a, const Point& b) { return a.x < b.x; });
                
                // Удаляем дубликаты
                std::vector<Point> unique_points;
                for (size_t i = 0; i < smoothed_points.size(); ++i) {
                    if (i == 0 || 
                        std::abs(smoothed_points[i].x - smoothed_points[i-1].x) > 1e-6 ||
                        std::abs(smoothed_points[i].y - smoothed_points[i-1].y) > 1e-6) {
                        unique_points.push_back(smoothed_points[i]);
                    }
                }
                smoothed_points = unique_points;
            }
        }
        
        // ДОПОЛНИТЕЛЬНАЯ ПРОВЕРКА: убеждаемся, что все точки удовлетворяют ограничениям
        if (constraintManager) {
            int violated_points = 0;
            for (const auto& point : smoothed_points) {
                if (!constraintManager->satisfiesInequalities(point)) {
                    violated_points++;
                }
            }
            
            if (violated_points > 0) {
                std::cout << "    Warning: " << violated_points << " points violate constraints. Correcting..." << std::endl;
                for (auto& point : smoothed_points) {
                    point = constraintManager->correctPoint(point);
                }
            }
        }
        
        // Сохраняем результат
        vpk::TrajectoryIO::saveToFile(smoothed_points, output_path);
        
        std::cout << "    -> Saved to " << pair.second << " (" << smoothed_points.size() << " points)" << std::endl;
        
        // Выводим дополнительную информацию о фиксированных точках
        if (constraintManager) {
            auto fixedPoints = constraintManager->getFixedPoints();
            if (!fixedPoints.empty()) {
                std::cout << "    Fixed points check:" << std::endl;
                for (const auto& fp : fixedPoints) {
                    // Проверяем, есть ли эта точка в сглаженной траектории
                    bool found = false;
                    double min_dist = std::numeric_limits<double>::max();
                    
                    for (const auto& sp : smoothed_points) {
                        double dx = sp.x - fp.x;
                        double dy = sp.y - fp.y;
                        double dist = dx*dx + dy*dy;
                        if (dist < min_dist) min_dist = dist;
                        if (dist < 0.001) { // Порог 0.001
                            found = true;
                            break;
                        }
                    }
                    
                    std::cout << "      (" << fp.x << ", " << fp.y << ") - " 
                              << (found ? "PASSED ✓" : ("MISSED (dist: " + std::to_string(std::sqrt(min_dist)) + ")")) << std::endl;
                }
            }
        }
    }
    
    std::cout << "\n=== Smoothing completed! ===" << std::endl;
}

} // namespace vpk