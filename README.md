# TangNano4K_TinyMPC_ADMM
Метод (ADMM, одна итерация):
  1) посчитать q, r, p        (линейная часть стоимости + связь с прошлой итерацией)
  2) backward pass  → d[i], p[i]   (Риккати-поправки)
  3) forward pass   → u = −K·x − d,  x = A·x + B·u + f   (прокатка траектории)
  4) проекция       → v = clamp(x+g), z = clamp(u+y)
  5) двойственные   → g += x−v,  y += u−z
  6) если max|x−v| < tol → стоп, иначе на шаг 1
<img width="1128" height="397" alt="image" src="https://github.com/user-attachments/assets/9723792a-5a77-436c-9758-1191a9bb5882" />

    for (int i = 0; i < solver->settings->max_iter; i++)
    {
        // Update linear control cost terms using reference trajectory, duals, and slack variables
        update_linear_cost(solver);

        // Solve linear system with Riccati and roll out to get new trajectory
        backward_pass_grad(solver);

        forward_pass(solver);

        // Project slack variables into feasible domain
        update_slack(solver);

        // Compute next iteration of dual variables
        update_dual(solver);

        solver->work->iter += 1;

        // Handle adaptive rho if enabled
        if (solver->settings->adaptive_rho) {
            // Calculate residuals for adaptive rho
            tinytype pri_res_input = (solver->work->u - solver->work->znew).cwiseAbs().maxCoeff();
            tinytype pri_res_state = (solver->work->x - solver->work->vnew).cwiseAbs().maxCoeff();
            tinytype dua_res_input = solver->cache->rho * (solver->work->znew - z_prev).cwiseAbs().maxCoeff();
            tinytype dua_res_state = solver->cache->rho * (solver->work->vnew - v_prev).cwiseAbs().maxCoeff();

            // Update rho every 5 iterations
            if (i > 0 && i % 5 == 0) {
                benchmark_rho_adaptation(
                    &adapter,
                    solver->work->x,
                    solver->work->u,
                    solver->work->vnew,
                    solver->work->znew,
                    solver->work->g,
                    solver->work->y,
                    solver->cache,
                    solver->work,
                    solver->work->N,
                    &rho_result
                );
                
                // Update matrices using Taylor expansion
                update_matrices_with_derivatives(solver->cache, rho_result.final_rho);
            }
        }
            
        // Store previous values for next iteration
        z_prev = solver->work->znew;
        v_prev = solver->work->vnew;

        // Check for whether cost is minimized by calculating residuals
        if (termination_condition(solver)) {
            solver->work->status = 1; // TINY_SOLVED

            // Save solution
            solver->solution->iter = solver->work->iter;
            solver->solution->solved = 1;
            solver->solution->x = solver->work->vnew;
            solver->solution->u = solver->work->znew;

            std::cout << "Solver converged in " << solver->work->iter << " iterations" << std::endl;

            return 0;
        }
TinyCashe
<img width="1079" height="746" alt="image" src="https://github.com/user-attachments/assets/b66c67be-8e71-48f2-90f3-38c4c5104748" />
<img width="1079" height="763" alt="image" src="https://github.com/user-attachments/assets/a8d69931-648d-4c14-b441-cf4e70012b7b" />
меняется ли она ВНУТРИ итерации ADMM?
  НЕТ  → ROM / RAM-загрузка при старте   (K, P, C1, C2, A, B, Q, R, f, bounds, xref, uref)
  ДА   → RAM или регистры                (x, u, v, z, g, y, q, r, p, d, z_prev, v_prev)

  // Вариант A: RAM (когда доступ последовательный, как у тебя)
soc_system_RAM x_ram (...);           // nx*N слов, адрес считается вручную

// Вариант B: unpacked-массив (когда нужен параллельный доступ, напр. K в MAC)
logic signed [15:0] K [4][12];        // nu × nx, читается целиком за такт
