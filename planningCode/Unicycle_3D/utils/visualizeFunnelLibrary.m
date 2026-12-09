clc; clearvars; close all;

load("../precomputedFunnelLibrary/library.mat");
addpath("./plottingFns/");

unicycleLibrary = {};

for x_final = -2:1:2
    for y_final = -4:8:4
        
        if x_final * y_final > 0 %1st and 3rd quadrants
            theta_vals = [pi/4, pi/3, pi/2];
        elseif x_final * y_final < 0 %2nd and 4th quadrants
            theta_vals = [pi/2, 2*pi/3, 3*pi/4];
        else
            theta_vals = pi/2;
        end
        
        for i = 1:numel(theta_vals)
            theta_i = theta_vals(i);
            
            for j = 1:numel(theta_vals)
                theta_f = theta_vals(j);

                unicycleLibrary{end+1} = funnelLibrary(num2str([x_final y_final theta_i theta_f]));
            end
        end
    end
end

% for x = -1:1:1
%     for y = -2:4:2
%         unicycleLibrary{end+1} = funnelLibrary(num2str([x y]));
%     end
% end

plot_funnel_panel(unicycleLibrary,  'unicycle',  '../paper_figures/unicycle_library', ...
                    Dims=[1 2], EllipseEvery=1, DPI=1000);