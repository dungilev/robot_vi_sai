function save_report_fig(fig_handle, filename)
%% Ham tu dong luu anh PNG 600 DPI vao thu muc results/
    root_dir = fileparts(fileparts(mfilename('fullpath')));
    out_path = fullfile(root_dir, 'results', [filename, '.png']);
    exportgraphics(fig_handle, out_path, 'Resolution', 600);
    fprintf('  -> Da xuat anh: results/%s.png\n', filename);
end