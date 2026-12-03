# TangNano4K_TinyMPC_ADMM
Метод (ADMM, одна итерация):
  1) посчитать q, r, p        (линейная часть стоимости + связь с прошлой итерацией)
  2) backward pass  → d[i], p[i]   (Риккати-поправки)
  3) forward pass   → u = −K·x − d,  x = A·x + B·u + f   (прокатка траектории)
  4) проекция       → v = clamp(x+g), z = clamp(u+y)
  5) двойственные   → g += x−v,  y += u−z
  6) если max|x−v| < tol → стоп, иначе на шаг 1
<img width="1128" height="397" alt="image" src="https://github.com/user-attachments/assets/9723792a-5a77-436c-9758-1191a9bb5882" />
<img width="1138" height="687" alt="image" src="https://github.com/user-attachments/assets/287ee8ea-9775-42af-be28-353f78c9cb77" />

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

<img width="1130" height="528" alt="image" src="https://github.com/user-attachments/assets/51170677-edf6-4aed-abcd-f46843b017ed" />

State INIT - Сброс статуса и счётчиков, начальная установка вспомогательных переменных.
primal_update_done становется истинным только после  + Обратный проход рикарти +Прямой проход
COST_UPDATE Обновление стоимости - после PRIMAL_UPDATE

В будущем: Адаптация rho. В C++ она выполняется после обновления двойственных переменных и до проверки сходимости. В вашем автомате отдельной стадии для неё нет, а rho каждый такт устанавливается в фиксированное значение. Значит, в показанном варианте адаптивное rho не реализовано. Если оно нужно, можно добавить стадию между DUAL_UPDATE и CHECK_CONVERGENCE или включить её в другой блок с понятным сигналом завершения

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
<img width="1123" height="818" alt="image" src="https://github.com/user-attachments/assets/b3d07081-294e-4497-aef7-03308f711837" />

