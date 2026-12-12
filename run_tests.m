root=fileparts(mfilename('fullpath')); results=runtests(fullfile(root,'tests')); disp(results); assert(all([results.Passed]),'Unit test failed.');
