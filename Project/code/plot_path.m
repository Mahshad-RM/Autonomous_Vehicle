function done = plot_path(GlobalPath, reducedMatrix, bs)
    %%% plot shortest path
    for i=1:length(GlobalPath)
        [dr_i, dr_j] = ind2mat(size(reducedMatrix), GlobalPath(i));
        plot(dr_j*bs,dr_i*bs,'or','MarkerFaceColor','b');
    end
    done = true;
end