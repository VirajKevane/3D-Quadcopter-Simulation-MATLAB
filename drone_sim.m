function drone_sim()
% DRONE_SIM  3D quadcopter simulator controlled with the laptop keyboard.
%
% CONTROLS (click on the figure window first)
%   Up / Down arrow    : climb / descend (throttle)
%   Left / Right arrow : yaw (rotate) left / right
%   W / S              : pitch forward / backward
%   A / D              : roll (strafe) left / right
%   R                  : reset drone     C : clear trail     Esc : quit

    close all;

    % ---------------- parameters ----------------
    g          = 9.81;          % gravity (m/s^2)
    L          = 0.45;          % arm offset (m)
    R          = 0.25;          % rotor radius (m)
    arena      = 10;            % half-size of flying area (m)
    maxTilt    = deg2rad(25);   % max pitch/roll angle
    tiltRate   = 6;             % how fast tilt follows command (1/s)
    drag       = 1.2;           % air drag coefficient
    climbSpeed = 3;             % max vertical speed (m/s)
    yawSpeed   = 1.5;           % yaw rate (rad/s)

    % ---------------- state ----------------
    pos = [0 0 0];  vel = [0 0 0];
    yaw = 0;  pitch = 0;  roll = 0;  spin = 0;
    held = {};

    % ---------------- figure & scene ----------------
    fig = figure('Name','3D Drone Simulator','NumberTitle','off', ...
        'Color','w','Position',[100 100 1000 700], ...
        'KeyPressFcn',@onKeyDown,'KeyReleaseFcn',@onKeyUp);
    ax = axes('Parent',fig);
    hold(ax,'on'); grid(ax,'on'); axis(ax,'equal');
    axis(ax,[-arena arena -arena arena 0 arena]);
    view(ax,40,25);
    xlabel(ax,'X (m)'); ylabel(ax,'Y (m)'); zlabel(ax,'Z (m)');

    % ground
    patch(ax,'XData',[-arena arena arena -arena],'YData',[-arena -arena arena arena], ...
        'ZData',[0 0 0 0],'FaceColor',[0.85 0.95 0.85],'EdgeColor','none');

    % drone body (hgtransform lets us move/rotate everything together)
    hg = hgtransform('Parent',ax);

    % centre box
    v = 0.2*[-1 -1 -0.3; 1 -1 -0.3; 1 1 -0.3; -1 1 -0.3; ...
             -1 -1  0.3; 1 -1  0.3; 1 1  0.3; -1 1  0.3];
    f = [1 2 3 4; 5 6 7 8; 1 2 6 5; 2 3 7 6; 3 4 8 7; 4 1 5 8];
    patch('Parent',hg,'Vertices',v,'Faces',f,'FaceColor',[0.2 0.2 0.25]);

    % arms + rotors (front rotors red, rear rotors blue -> shows direction)
    rp  = [ L  L; L -L; -L  L; -L -L];
    col = {'r','r','b','b'};
    plot3(hg,[ L -L],[ L -L],[0 0],'k','LineWidth',3);
    plot3(hg,[ L -L],[-L  L],[0 0],'k','LineWidth',3);
    th = linspace(0,2*pi,30);
    hr = gobjects(4,1);
    for i = 1:4
        hr(i) = hgtransform('Parent',hg, ...
            'Matrix',makehgtform('translate',[rp(i,:) 0.06]));
        patch('Parent',hr(i),'XData',R*cos(th),'YData',R*sin(th), ...
            'ZData',zeros(size(th)),'FaceColor',col{i},'FaceAlpha',0.25, ...
            'EdgeColor',col{i});
        plot3(hr(i),[-R R],[0 0],[0 0],col{i},'LineWidth',2);   % blade
    end

    shadow = plot3(ax,0,0,0.01,'o','MarkerSize',10, ...
        'MarkerFaceColor',[0.4 0.4 0.4],'MarkerEdgeColor','none');
    trail  = animatedline(ax,'Color',[0.1 0.4 0.9],'LineWidth',1);

    % ---------------- main loop ----------------
    t0 = tic;  tPrev = 0;
    while ishandle(fig)
        t  = toc(t0);
        dt = min(t - tPrev, 0.05);
        tPrev = t;

        % ---- read keys ----
        up    = any(strcmp(held,'uparrow'));
        down  = any(strcmp(held,'downarrow'));
        yl    = any(strcmp(held,'leftarrow'));
        yr    = any(strcmp(held,'rightarrow'));
        fwd   = any(strcmp(held,'w'));
        back  = any(strcmp(held,'s'));
        left  = any(strcmp(held,'a'));
        right = any(strcmp(held,'d'));

        flying = pos(3) > 0.05 || up;

        % ---- attitude commands (smoothly follow target) ----
        pitchT = maxTilt*(fwd - back);
        rollT  = maxTilt*(right - left);
        if ~flying, pitchT = 0; rollT = 0; end
        pitch = pitch + (pitchT - pitch)*min(1, tiltRate*dt);
        roll  = roll  + (rollT  - roll )*min(1, tiltRate*dt);
        if flying
            yaw = yaw + yawSpeed*(yl - yr)*dt;   % left arrow = counter-clockwise
        end

        % ---- horizontal dynamics (tilt -> acceleration) ----
        aBody = [g*tan(pitch); -g*tan(roll)];
        aW = [cos(yaw) -sin(yaw); sin(yaw) cos(yaw)] * aBody;
        vel(1:2) = vel(1:2) + (aW.' - drag*vel(1:2))*dt;

        % ---- vertical dynamics ----
        vzT = climbSpeed*(up - down);
        vel(3) = vel(3) + (vzT - vel(3))*min(1, 5*dt);

        pos = pos + vel*dt;

        % ---- ground & arena limits ----
        if pos(3) <= 0
            pos(3) = 0;  vel = [0 0 0];  pitch = 0;  roll = 0;
        end
        pos(3) = min(pos(3), arena);
        for k = 1:2
            if abs(pos(k)) > arena
                pos(k) = sign(pos(k))*arena;  vel(k) = 0;
            end
        end

        % ---- rotor spin ----
        spin = spin + (8 + 40*flying)*dt*10;
        for i = 1:4
            s = 1 - 2*mod(i,2);     % alternate spin direction
            hr(i).Matrix = makehgtform('translate',[rp(i,:) 0.06], ...
                'zrotate',s*spin);
        end

        % ---- draw ----
        hg.Matrix = makehgtform('translate',pos,'zrotate',yaw, ...
            'yrotate',pitch,'xrotate',roll);
        set(shadow,'XData',pos(1),'YData',pos(2));
        if flying, addpoints(trail,pos(1),pos(2),pos(3)); end
        title(ax,sprintf('Alt %.1f m | Speed %.1f m/s | Yaw %.0f deg', ...
            pos(3), norm(vel), mod(rad2deg(yaw),360)));
        drawnow limitrate;
    end

    % ---------------- callbacks (nested -> share variables) ----------------
    function onKeyDown(~,e)
        k = e.Key;
        if strcmp(k,'escape'), close(fig); return; end
        if strcmp(k,'r'), pos=[0 0 0]; vel=[0 0 0]; yaw=0; pitch=0; roll=0; return; end
        if strcmp(k,'c'), clearpoints(trail); return; end
        if ~any(strcmp(held,k)), held = [held, {k}]; end
    end

    function onKeyUp(~,e)
        held = held(~strcmp(held,e.Key));
    end
end
