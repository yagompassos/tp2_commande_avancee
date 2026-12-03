using Distributed
addprocs(3) # creation de workers 2 3 et 4

@everywhere using Optim
@everywhere using LinearAlgebra
@everywhere using Ipopt
@everywhere using JuMP
@everywhere using Statistics



# Connection CoppeliaSim
@everywhere begin
    const current_dir = @__DIR__
    PATHCSIM = joinpath(current_dir, "lib")
    include(joinpath(PATHCSIM, "lib-robotique.jl"))
    include(joinpath(PATHCSIM, "Lib-CSim.jl"))

    global rob = CreateRobotKukaLwr()
    # Temps mesurées en 4.a)
    global dt_chemin = 0.200
    global dt_mgi = 0.02
    global dt_comms = 0.08
end

# process principale (1)
clientID = startsimulation(simx_opmode_oneshot)
θ_init = [0.143019, -0.109465, -0.011994, -1.1788, -0.154233, 0.93555, 0.264868]
init_pos()
Pos_init = [-0.3668, -0.0379, 0.8634]
Pos_ref = [0.0, -0.0379, 0.5]

# pour l'optimisation du polynome
circle1 = [-0.15, 0.5]
circle2 = [0.0, 0.0]
r1 = 0.15
r2 = 0.2

function trajectory_optimization(pa, pb, circle_center_1, circle_center_2, R1, R2)
    xₐ, zₐ = pa
    xᵦ, zᵦ = pb
    ox1, oz1 = circle_center_1
    ox2, oz2 = circle_center_2

    model = Model(Ipopt.Optimizer)

    @variable(model, c[1:6])

    @objective(model, Min, c[3]^2 + c[4]^2 + c[5]^2 + c[6]^2)

    @constraint(model, c[1] + c[2]*xₐ + c[3]*xₐ^2 + c[4]*xₐ^3 + c[5]*xₐ^4 + c[6]*xₐ^5 == zₐ)
    @constraint(model, c[1] + c[2]*xᵦ + c[3]*xᵦ^2 + c[4]*xᵦ^3 + c[5]*xᵦ^4 + c[6]*xᵦ^5 == zᵦ)

    x_samples = range(xₐ, xᵦ, length=150)
    for x in x_samples
        z = c[1] + c[2]*x + c[3]*x^2 + c[4]*x^3 + c[5]*x^4 + c[6]*x^5
        @NLconstraint(model, (x - ox1)^2 + (z - oz1)^2 ≥ R1^2)
        @NLconstraint(model, (x - ox2)^2 + (z - oz2)^2 ≥ R2^2)
    end

    optimize!(model)
    c_opt = value.(c)
    return c_opt
end

c_opt_val = trajectory_optimization((Pos_init[1], Pos_init[3]), (Pos_ref[1], Pos_ref[3]), circle1, circle2, r1, r2)
x_traj_val = collect(range(Pos_init[1], Pos_ref[1], length=50))

@eval @everywhere begin
    global c_opt = $c_opt_val
    global x_traj = $x_traj_val
    global x_idx = 1
    global θ_cmd = $θ_init
    global Pos_desirée = $Pos_init
    global clientID = $clientID
    # benchmark hisotrique de tâche de chemin
    global dt_chemin_hist = Float64[]
    global exec_chemin_hist = Float64[]
    global t_last_chemin = NaN
    # benchmark hisotrique de tâche de mgi
    global dt_mgi_hist = Float64[]
    global exec_mgi_hist = Float64[]
    global t_last_mgi = NaN
    # benchmark hisotrique de tâche de communication
    global dt_comms_hist = Float64[]
    global exec_comms_hist = Float64[]
    global erro_hist = Float64[]
    global t_last_comms = NaN
end

const ch_pos = RemoteChannel(() -> Channel{Vector{Float64}}(1))
const ch_theta = RemoteChannel(() -> Channel{Vector{Float64}}(1))
put!(ch_pos, copy(Pos_init))
put!(ch_theta, copy(θ_init))

@everywhere function update_channel!(ch, val)
    isready(ch) && take!(ch)
    put!(ch, val)
end

@everywhere function read_channel(ch, default)
    if isready(ch)
        val = fetch(ch)
        return val
    end
    return default
end

# tache 1 : MGI
try
@everywhere function task_mgi(::Timer)
    global t_last_mgi, θ_cmd, Pos_desirée
    Pos_desirée = read_channel($ch_pos, Pos_desirée)
    now = time()
    !isnan(t_last_mgi) && push!(dt_mgi_hist, now - t_last_mgi)
    t_last_mgi = now

    t_exec = @elapsed begin
        f(q) = norm(Pos_desirée - MGD(q, rob)[1:3, 4])^2
        res = optimize(f, θ_cmd, LBFGS())
        θ_cmd = Optim.minimizer(res)
    end
    update_channel!($ch_theta, θ_cmd)
    push!(exec_mgi_hist, t_exec)
end
catch e; @error "Erro na task" exception=(e, catch_backtrace()); end

# Tache 2 : envoi vers coppelia
try
@everywhere function task_coppelia(::Timer)
    global t_last_comms, θ_cmd, Pos_desirée
    θ_cmd = read_channel($ch_theta, θ_cmd)
    now = time()
    !isnan(t_last_comms) && push!(dt_comms_hist, now - t_last_comms)
    t_last_comms = now

    t_exec = @elapsed begin
        controlrobot(θ_cmd, clientID, simx_opmode_oneshot, simx_opmode_oneshot, 7, objectname_kuka)
    end
    push!(exec_comms_hist, t_exec)

    pos_atual = MGD(θ_cmd, rob)[1:3, 4]
    Pos_desirée = read_channel($ch_pos, Pos_desirée)
    push!(erro_hist, norm(Pos_desirée - pos_atual))
end
catch e; @error "Erro na task" exception=(e, catch_backtrace()); end

# tache 3 : génération de chemin
try
    @everywhere function task_chemin(::Timer)
        global x_idx, Pos_desirée, c_opt, x_traj, t_last_chemin
        now = time()
        !isnan(t_last_chemin) && push!(dt_chemin_hist, now - t_last_chemin)
        t_last_chemin = now

        t_exec = @elapsed begin
            x = x_traj[x_idx]
            z = c_opt[1] + c_opt[2]*x + c_opt[3]*x^2 + c_opt[4]*x^3 + c_opt[5]*x^4 + c_opt[6]*x^5
            Pos_desirée = [x, -0.0379, z]
            update_channel!($ch_pos, Pos_desirée)
            x_idx = min(x_idx + 1, length(x_traj))
        end
        push!(exec_chemin_hist, t_exec)
    end
catch e; @error "Erro na task" exception=(e, catch_backtrace()); end

@everywhere start_chemin() = (global timer_chemin = Timer(task_chemin, 0.0, interval = dt_chemin); nothing)
@everywhere start_mgi()    = (global timer_mgi    = Timer(task_mgi,    0.0, interval = dt_mgi);    nothing)
@everywhere start_comms()  = (global timer_comms  = Timer(task_coppelia, 0.0, interval = dt_comms); nothing)

@everywhere stop_chemin() = (close(timer_chemin); return (dt_chemin_hist, exec_chemin_hist))
@everywhere stop_mgi()    = (close(timer_mgi);    return (dt_mgi_hist, exec_mgi_hist))
@everywhere stop_comms()  = (close(timer_comms);  return (dt_comms_hist, exec_comms_hist, erro_hist))

remotecall_fetch(start_chemin, 2) #launch workers 2, 3 et 4
remotecall_fetch(start_mgi,    3)
remotecall_fetch(start_comms,  1)

sleep(30.0)

dt_chemin_h, exec_chemin_h = remotecall_fetch(stop_chemin, 2) # close workers
dt_mgi_h,    exec_mgi_h    = remotecall_fetch(stop_mgi,    3)
dt_comms_h,  exec_comms_h, erro_h = stop_comms()

stopsimulation(clientID, simx_opmode_oneshot)

@everywhere function print_results(nome, dt_nom, dt_real, t_exec)
    println("[$nome]")
    println("  Appels: ", length(t_exec), " (cible ~", round(Int, 30.0 / dt_nom), ")")
    if isempty(dt_real) || isempty(t_exec)
        println("  Aucune donnée enregistrée.")
        return
    end
    println("  Période réelle (s): moyenne = ", round(mean(dt_real), digits=4),
            " | max = ", round(maximum(dt_real), digits=4),
            " | nominale = ", dt_nom)
    println("  Temps exec (ms) : moyenne = ", round(mean(t_exec)*1000, digits=2),
            " | max = ", round(maximum(t_exec)*1000, digits=2))
end

print_results("Chemin", dt_chemin, dt_chemin_h, exec_chemin_h)
print_results("MGI",    dt_mgi,    dt_mgi_h,    exec_mgi_h)
print_results("Comms",  dt_comms,  dt_comms_h,  exec_comms_h)
if isempty(erro_h)
    println("[Erreur de poursuite (m)] Aucune donnée enregistrée.")
else
    println("[Erreur de poursuite (m)] moyenne = ", round(mean(erro_h), digits=5), " | max = ", round(maximum(erro_h), digits=5))
end